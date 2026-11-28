"""Cartographer /tracked_pose -> TF carto_map -> carto_base_link (+ /carto_loc/pose in map).

Cartographer runs with publish_to_tf = false so it does not fight KISS-ICP over base_link.
/tracked_pose is the tracking frame (imu_link_upright) in carto_map; this node turns it into the base_link
pose (via the static base_link -> imu_link_upright), projects it to 2D and publishes it as its own frame.
/carto_loc/pose is the same pose expressed in the GLIM map frame (via map -> carto_map).

It also publishes the static base_link -> imu_link_upright: the MicroStrain position with the
base_link orientation. Cartographer tracks that frame instead of the upside-down imu_link, so its
gravity alignment is well defined (no arbitrary map yaw) and /initialpose (a base_link pose) maps
directly onto the tracking frame. It must be colocated with imu_link (Cartographer CHECKs this).

map -> carto_map (static) is also published here: from maps/<map>/carto_to_glim.yaml when it was
made by the trajectory method, otherwise computed now from Cartographer's trajectory 0
(/trajectory_query) vs GLIM's trajectory (align_maps.align_traj) and saved; grid ICP as fallback.

For comparing with KISS in RViz, /scan is republished as /carto_loc/scan in carto_gl5_laser, a copy of
gl5_laser hung under carto_base_link (static, same offset as base_link -> gl5_laser).
"""
import math
import os

import numpy as np
import rclpy
import yaml
from cartographer_ros_msgs.srv import TrajectoryQuery
from geometry_msgs.msg import PoseStamped, TransformStamped
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, StaticTransformBroadcaster, TransformBroadcaster


def _mat(q, p):
    x, y, z, w = q
    R = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                  [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                  [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = R, p
    return T


def static_tf_buffer(node):
    """tf2 Buffer fed from /tf_static only. A TransformListener also decodes the dynamic /tf (~310 Hz on the
    car: KISS + Cartographer), which cost this Python node 10-20 % CPU for nothing: only static frames
    (sensor mounts, map -> carto_map) are looked up here."""
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from tf2_msgs.msg import TFMessage
    buf = Buffer()

    def cb(msg):
        for t in msg.transforms:
            buf.set_transform_static(t, 'static_tf_buffer')
    qos = QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
    node._static_tf_sub = node.create_subscription(TFMessage, '/tf_static', cb, qos)
    return buf


class Bridge(Node):
    def __init__(self):
        super().__init__('carto_tf_bridge')
        self.carto_map = self.declare_parameter('carto_map_frame', 'carto_map').value
        self.child = self.declare_parameter('child_frame', 'carto_base_link').value
        self.base = self.declare_parameter('base_frame', 'base_link').value
        self.tracking = self.declare_parameter('tracking_frame', 'imu_link_upright').value
        self.imu = self.declare_parameter('imu_frame', 'imu_link').value
        self.map = self.declare_parameter('map_frame', 'map').value
        self.laser = self.declare_parameter('laser_frame', 'gl5_laser').value
        self.carto_laser = 'carto_' + self.laser
        self.lidar = self.declare_parameter('glim_lidar_frame', 'livox_frame').value
        # tracking frame the map's trajectory 0 was built with (mapping_2d.lua)
        self.map_tracking = self.declare_parameter('map_tracking_frame', 'imu_link').value
        self.map_dir = os.path.expanduser(self.declare_parameter('map_dir', '').value)
        self.map_name = self.declare_parameter('map_name', '').value
        self.statics = []
        self.traj_cli = self.create_client(TrajectoryQuery, '/trajectory_query')
        self.buf = static_tf_buffer(self)
        self.tfb = TransformBroadcaster(self)
        self.pub = self.create_publisher(PoseStamped, '/carto_loc/pose', 10)
        self.T_track_base = None
        self.T_map_carto = None
        self.create_subscription(PoseStamped, '/tracked_pose', self.cb, 50)
        self.stb = StaticTransformBroadcaster(self)
        self.upright_timer = self.create_timer(0.2, self.publish_upright)
        self.scan_pub = self.create_publisher(LaserScan, '/carto_loc/scan', qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/scan', self.scan_cb, qos_profile_sensor_data)

    def scan_cb(self, m):
        m.header.frame_id = self.carto_laser
        self.scan_pub.publish(m)

    def publish_upright(self):
        try:
            p = self.buf.lookup_transform(self.base, self.imu, Time()).transform.translation
            las = self.buf.lookup_transform(self.base, self.laser, Time())
        except Exception as e:
            self.get_logger().info(f'waiting for static TFs: {e}', throttle_duration_sec=5.0)
            return
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id, t.child_frame_id = self.base, self.tracking
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = p.x, p.y, p.z
        t.transform.rotation.w = 1.0
        las.header.stamp = t.header.stamp
        las.header.frame_id, las.child_frame_id = self.child, self.carto_laser
        self._add_static([t, las])
        self.upright_timer.cancel()
        self.get_logger().info(f'static {self.base} -> {self.tracking} at ({p.x:.3f}, {p.y:.3f}, {p.z:.3f})')
        self.align_timer = self.create_timer(1.0, self.start_alignment)

    def _add_static(self, ts):
        # /tf_static is transient-local depth 1: always send every static of this node together
        kids = {t.child_frame_id for t in ts}
        self.statics = [s for s in self.statics if s.child_frame_id not in kids] + list(ts)
        self.stb.sendTransform(self.statics)

    def _publish_map_tf(self, r):
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id, t.child_frame_id = self.map, self.carto_map
        t.transform.translation.x, t.transform.translation.y = float(r['x']), float(r['y'])
        t.transform.rotation.z, t.transform.rotation.w = math.sin(r['yaw'] / 2), math.cos(r['yaw'] / 2)
        self._add_static([t])
        self.T_map_carto = None   # re-read in cb
        res = r.get('residual_cm')
        self.get_logger().info(f"{self.map} -> {self.carto_map}: x {r['x']:.3f} y {r['y']:.3f} "
                               f"yaw {math.degrees(r['yaw']):.2f} deg ({r.get('method', 'grid')}"
                               + (f", residual median {res['median']} cm p95 {res['p95']} cm" if res else '') + ')')

    def start_alignment(self):
        self.align_timer.cancel()
        if not self.map_dir:
            return
        f = os.path.join(self.map_dir, 'carto_to_glim.yaml')
        if os.path.isfile(f):
            r = yaml.safe_load(open(f))
            if r.get('method') == 'trajectory':
                return self._publish_map_tf(r)
        self.traj_cli.wait_for_service(timeout_sec=10.0)
        self.traj_cli.call_async(TrajectoryQuery.Request(trajectory_id=0)).add_done_callback(self._on_traj)

    def _on_traj(self, fut):
        from unicorn_slam import align_maps
        glim = os.path.join(self.map_dir, 'glim', '.work', 'dump', 'traj_lidar.txt')
        try:
            tr = fut.result().trajectory
            r = align_maps.align_traj(
                [p.header.stamp.sec + p.header.stamp.nanosec * 1e-9 for p in tr],
                [_mat((p.pose.orientation.x, p.pose.orientation.y, p.pose.orientation.z, p.pose.orientation.w),
                      (p.pose.position.x, p.pose.position.y, p.pose.position.z)) for p in tr],
                np.linalg.inv(self._lookup(self.base, self.map_tracking)), glim,
                np.linalg.inv(self._lookup(self.base, self.lidar)))
            align_maps.save(self.map_dir, r)
        except Exception as e:
            self.get_logger().warn(f'trajectory alignment failed ({e}); using grid ICP')
            try:
                r = align_maps.ensure(self.map_dir, self.map_name)
            except Exception as e2:
                self.get_logger().error(f'grid alignment failed too ({e2}): map -> carto_map = identity')
                r = {'x': 0.0, 'y': 0.0, 'yaw': 0.0, 'method': 'identity'}
        self._publish_map_tf(r)

    def _lookup(self, parent, child):
        t = self.buf.lookup_transform(parent, child, Time()).transform
        return _mat((t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w),
                    (t.translation.x, t.translation.y, t.translation.z))

    def cb(self, m):
        try:
            if self.T_track_base is None:
                self.T_track_base = self._lookup(self.tracking, self.base)
            if self.T_map_carto is None:
                self.T_map_carto = self._lookup(self.map, self.carto_map)
        except Exception as e:  # static TFs not there yet
            self.get_logger().info(f'waiting for TF: {e}', throttle_duration_sec=5.0)
            if self.T_track_base is None:
                return
        o, p = m.pose.orientation, m.pose.position
        T = _mat((o.x, o.y, o.z, o.w), (p.x, p.y, p.z)) @ self.T_track_base
        self._send(m.header.stamp, self.carto_map, T, tf=True)
        if self.T_map_carto is not None:
            self._send(m.header.stamp, self.map, self.T_map_carto @ T, tf=False)

    def _send(self, stamp, frame, T, tf):
        yaw = math.atan2(T[1, 0], T[0, 0])
        qz, qw = math.sin(yaw / 2), math.cos(yaw / 2)
        if tf:
            t = TransformStamped()
            t.header.stamp, t.header.frame_id, t.child_frame_id = stamp, frame, self.child
            t.transform.translation.x, t.transform.translation.y = float(T[0, 3]), float(T[1, 3])
            t.transform.rotation.z, t.transform.rotation.w = qz, qw
            self.tfb.sendTransform(t)
        else:
            ps = PoseStamped()
            ps.header.stamp, ps.header.frame_id = stamp, frame
            ps.pose.position.x, ps.pose.position.y = float(T[0, 3]), float(T[1, 3])
            ps.pose.orientation.z, ps.pose.orientation.w = qz, qw
            self.pub.publish(ps)


def main():
    rclpy.init()
    rclpy.spin(Bridge())


if __name__ == '__main__':
    main()
