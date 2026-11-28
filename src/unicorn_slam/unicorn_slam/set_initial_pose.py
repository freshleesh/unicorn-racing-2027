#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy
from geometry_msgs.msg import PoseWithCovarianceStamped
from cartographer_ros_msgs.srv import FinishTrajectory, StartTrajectory
import math
import time

from rclpy.time import Time
from tf2_ros import Buffer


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


class SetInitialPose(Node):
    def __init__(self):
        super().__init__('set_initial_pose_node')

        # Declare and get parameters
        self.declare_parameter('config_dir', '')
        self.declare_parameter('config_base', 'localization_2d.lua')

        self.config_dir = self.get_parameter('config_dir').value
        self.config_base = self.get_parameter('config_base').value
        # RViz sends /initialpose in its fixed frame (map = GLIM); Cartographer wants carto_map.
        self.declare_parameter('carto_map_frame', 'carto_map')
        self.carto_map = self.get_parameter('carto_map_frame').value
        # Cartographer's initial pose is the TRACKING frame pose, RViz gives base_link.
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('tracking_frame', 'imu_link_upright')
        self.base = self.get_parameter('base_frame').value
        self.tracking = self.get_parameter('tracking_frame').value
        self.tf_buf = static_tf_buffer(self)

        self.get_logger().info(f'Config directory: {self.config_dir}')
        self.get_logger().info(f'Config basename: {self.config_base}')

        # Create service clients for Cartographer
        self.finish_trajectory_client = self.create_client(
            FinishTrajectory, '/finish_trajectory')
        self.start_trajectory_client = self.create_client(
            StartTrajectory, '/start_trajectory')

        # Wait for services to be available
        self.get_logger().info('Waiting for Cartographer services...')
        self.finish_trajectory_client.wait_for_service(timeout_sec=5.0)
        self.start_trajectory_client.wait_for_service(timeout_sec=5.0)
        self.get_logger().info('Cartographer services available!')

        # Subscribe to initial pose from RViz. RViz's "2D Pose Estimate" tool
        # publishes /initialpose as BEST_EFFORT; a RELIABLE subscriber (the default
        # you get by passing depth=10) is QoS-incompatible and receives NOTHING
        # ("incompatible QoS ... No messages will be received ... RELIABILITY"), so
        # clicking the tool never fires the callback. A BEST_EFFORT subscriber
        # accepts a best-effort OR a reliable publisher, so it works either way.
        initialpose_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=10)
        self.subscription = self.create_subscription(
            PoseWithCovarianceStamped,
            '/initialpose',
            self.initial_pose_callback,
            initialpose_qos)

        # 0 is the one we saved during mapping, so in localization we start trajectory 1
        self.trajectory_num = 1

        self.get_logger().info("Click the '2D Pose Estimate' button in RViz to set the robot's pose...")

    def initial_pose_callback(self, msg):
        self.get_logger().info(f'Initial position: ({msg.pose.pose.position.x}, {msg.pose.pose.position.y}, {msg.pose.pose.position.z})')
        self.get_logger().info(f'Initial orientation: ({msg.pose.pose.orientation.x}, {msg.pose.pose.orientation.y}, {msg.pose.pose.orientation.z}, {msg.pose.pose.orientation.w})')

        # Store the pose message for later use (in carto_map)
        if msg.header.frame_id and msg.header.frame_id != self.carto_map:
            try:
                self._to_carto_map(msg)
            except Exception as e:
                self.get_logger().error(f'cannot transform {msg.header.frame_id} -> {self.carto_map}: {e}')
                return
        try:
            self._base_to_tracking(msg)
        except Exception as e:
            self.get_logger().error(f'cannot look up {self.base} -> {self.tracking}: {e}')
            return
        self.current_pose_msg = msg

        # Finish current trajectory
        self.get_logger().info(f'Finishing trajectory {self.trajectory_num}')
        finish_req = FinishTrajectory.Request()
        finish_req.trajectory_id = self.trajectory_num

        finish_future = self.finish_trajectory_client.call_async(finish_req)
        finish_future.add_done_callback(self.finish_trajectory_callback)

    def _to_carto_map(self, msg):
        """2D-transform msg (in place) from its frame into carto_map."""
        t = self.tf_buf.lookup_transform(self.carto_map, msg.header.frame_id, Time()).transform
        r, q = t.rotation, msg.pose.pose.orientation
        a = math.atan2(2 * (r.w * r.z + r.x * r.y), 1 - 2 * (r.y * r.y + r.z * r.z))
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)) + a
        p = msg.pose.pose.position
        x = t.translation.x + math.cos(a) * p.x - math.sin(a) * p.y
        y = t.translation.y + math.sin(a) * p.x + math.cos(a) * p.y
        p.x, p.y, p.z = x, y, 0.0
        q.x, q.y, q.z, q.w = 0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2)
        msg.header.frame_id = self.carto_map
        self.get_logger().info(f'initial pose in {self.carto_map}: ({x:.2f}, {y:.2f}, {math.degrees(yaw):.1f} deg)')

    def _base_to_tracking(self, msg):
        """Move the (2D, base_link) pose in place to the tracking frame origin."""
        o = self.tf_buf.lookup_transform(self.base, self.tracking, Time()).transform.translation
        q, p = msg.pose.pose.orientation, msg.pose.pose.position
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        p.x += math.cos(yaw) * o.x - math.sin(yaw) * o.y
        p.y += math.sin(yaw) * o.x + math.cos(yaw) * o.y

    def finish_trajectory_callback(self, future):
        """Callback when finish trajectory is done"""
        try:
            result = future.result()
            if result is not None:
                self.get_logger().info('Trajectory finished successfully')
                # Schedule start_trajectory to run after a small delay (one-shot timer)
                self._start_timer = self.create_timer(0.5, self._start_trajectory_once)
            else:
                self.get_logger().warn('Failed to finish trajectory')
        except Exception as e:
            self.get_logger().error(f'Error finishing trajectory: {str(e)}')

    def _start_trajectory_once(self):
        """One-shot timer callback to start new trajectory"""
        self._start_timer.cancel()
        self.destroy_timer(self._start_timer)
        self.start_new_trajectory()

    def start_new_trajectory(self):
        """Start new trajectory with initial pose"""
        self.get_logger().info('Starting new trajectory with initial pose')
        start_req = StartTrajectory.Request()
        start_req.configuration_directory = self.config_dir
        start_req.configuration_basename = self.config_base
        start_req.use_initial_pose = True
        start_req.initial_pose.position.x = self.current_pose_msg.pose.pose.position.x
        start_req.initial_pose.position.y = self.current_pose_msg.pose.pose.position.y
        start_req.initial_pose.position.z = self.current_pose_msg.pose.pose.position.z
        start_req.initial_pose.orientation.x = self.current_pose_msg.pose.pose.orientation.x
        start_req.initial_pose.orientation.y = self.current_pose_msg.pose.pose.orientation.y
        start_req.initial_pose.orientation.z = self.current_pose_msg.pose.pose.orientation.z
        start_req.initial_pose.orientation.w = self.current_pose_msg.pose.pose.orientation.w
        start_req.relative_to_trajectory_id = 0

        start_future = self.start_trajectory_client.call_async(start_req)
        start_future.add_done_callback(self.start_trajectory_callback)

    def start_trajectory_callback(self, future):
        """Callback when start trajectory is done"""
        try:
            result = future.result()
            if result is not None:
                self.get_logger().info(f'New trajectory started with ID: {result.trajectory_id}')
                self.trajectory_num += 1
            else:
                self.get_logger().error('Failed to start new trajectory')
        except Exception as e:
            self.get_logger().error(f'Error starting new trajectory: {str(e)}')


def main(args=None):
    rclpy.init(args=args)
    node = SetInitialPose()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.get_logger().info('Shutting down set_initial_pose_node...')
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
