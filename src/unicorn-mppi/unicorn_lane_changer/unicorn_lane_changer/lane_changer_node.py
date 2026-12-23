"""Lane changer node: car position and line requests in, state and the reference line for the controller out."""
import json
import math
import os
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Point, PoseArray
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Empty, Int8, String
from visualization_msgs.msg import Marker, MarkerArray

from unicorn_lane_changer.avoidance import AvoidanceConfig, ObstacleMemory
from unicorn_lane_changer.lane_set import LaneSet
from unicorn_lane_changer.local_path import path_columns, stations_ahead
from unicorn_lane_changer.obstacle_points import Sightings, circles, cloud_xy, widen
from unicorn_lane_changer.state_machine import LaneStateMachine
from unicorn_lane_changer.transition import TransitionConfig
from unicorn_speed_fit.apply import RESET_TOPIC, TOPIC
from unicorn_mppi_msgs.msg import LaneState, ObstacleCircles, ReferenceLine

COLORS = [(1.0, 1.0, 1.0), (0.2, 0.5, 1.0), (1.0, 0.6, 0.1), (0.2, 0.9, 0.3), (1.0, 0.3, 0.3), (0.7, 0.4, 1.0)]


class LaneChanger(Node):
    def __init__(self):
        super().__init__('lane_changer')
        p = lambda name, value: self.declare_parameter(name, value).value  # noqa: E731
        name = p('map', '')
        root = p('maps_root', '') or os.path.join(os.environ.get('UNICORN_WS', ''), 'maps')
        if not name:
            raise RuntimeError('set the map parameter')
        self.lanes = LaneSet.load(os.path.join(root, name, 'raceline'))
        self.odom_timeout = p('odom_timeout', 0.2)
        rate = p('rate', 50.0)
        # of the controller; ff reports its own, which can change live
        self.scale = self.default_scale = p('speed_scale', 1.0)
        self.scale_time = -math.inf
        defaults = TransitionConfig()
        config = TransitionConfig(**{k: p(f'transition.{k}', v) for k, v in vars(defaults).items()})
        avoidance = AvoidanceConfig(**{k: p(f'avoidance.{k}', v) for k, v in vars(AvoidanceConfig()).items()})
        self.machine = LaneStateMachine(self.lanes, config, p('arrive_error', 0.15), avoidance)
        self.config = {'transition': config, 'avoidance': avoidance}
        self.avoid = p('avoid', False)
        self.memory = ObstacleMemory(p('obstacle_radius', 0.15), p('obstacle_confirm', 2), p('obstacle_forget', 0.3),
                                     surface_offset=p('obstacle_surface_offset', 0.12))
        self.replan_period = p('replan_period', 0.06)
        self.planned = -math.inf
        self.add_on_set_parameters_callback(self.on_parameters)
        self.odom, self.index, self.sent = None, None, 0

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status_pub = self.create_publisher(String, '/lane_changer/status', 10)
        # A rosbag2 recorder that does not have our message types stops looking for topics when it meets one.
        self.reference_pub = self.state_pub = None
        if p('own_messages', True):
            self.reference_pub = self.create_publisher(ReferenceLine, '/lane_changer/reference', latched)
            self.state_pub = self.create_publisher(LaneState, '/lane_changer/state', 10)
        self.lanes_pub = self.create_publisher(MarkerArray, '/lane_changer/lanes', latched)
        self.active_pub = self.create_publisher(Marker, '/lane_changer/active', latched)
        self.maneuver_pub = self.create_publisher(String, '/lane_changer/maneuver', latched)
        topic = p('obstacle_topic', '/obstacles/poses')
        with_diameters = p('obstacle_circles_topic', '')
        # clouds of an obstacle map that confirms and remembers by itself
        clouds = [c for c in p('obstacle_cloud_topics', ['']) if c]
        self.clouds, self.cloud_time = {}, None
        self.min_radius = p('obstacle_min_radius', 0.17)    # [m] of an object in the clouds
        # the cloud that keeps obstacles unseen, and the topic that says which ones the lidar hits now
        self.kept_cloud, visible = p('kept_cloud_topic', ''), p('visible_topic', '')
        self.sightings, self.visible_time = Sightings(0.5 * self.lanes.base.length), -math.inf
        self.driven, self.last = 0.0, None
        if self.avoid and self.kept_cloud and visible:
            from ur_msgs.msg import ObstacleArray       # only ur-racestack has it
            self.create_subscription(ObstacleArray, visible, self.on_visible, qos_profile_sensor_data)
        if self.avoid and clouds:
            for c in clouds:
                self.create_subscription(PointCloud2, c, lambda m, c=c: self.on_cloud(c, m), 1)
            self.create_timer(2.0, self.check_clouds)
        elif self.avoid and with_diameters:
            self.create_subscription(ObstacleCircles, with_diameters, self.on_circles, 10)
        elif self.avoid:
            self.create_subscription(PoseArray, topic, self.on_obstacles, qos_profile_sensor_data)
        self.create_subscription(Odometry, p('odom_topic', '/state_estimator/odom'), self.on_odom, 10)
        self.create_subscription(Int8, '/lane_changer/request', self.on_request, 10)
        self.create_subscription(String, '/ff/state', self.on_ff_state, 10)

        # what the speed fit node publishes stays in use when that node is stopped
        self.file_speeds = self.lanes.v.copy(), {k: self.lanes.limits[k] for k in ('a_y', 'a_acc', 'a_dec')}
        self.estimate = None
        self.create_subscription(String, TOPIC, self.on_speeds, latched)
        self.create_subscription(Empty, RESET_TOPIC, self.on_speed_reset, 10)

        self.path_pub = None
        path_topic = p('path_topic', '')        # for controllers that follow a planner's local path (ur-racestack)
        self.path_length = p('path_length', 15.0)
        if path_topic:
            # only ur-racestack has these messages; everything else here has to run without them
            from ur_msgs.msg import BehaviorStrategy, Wpnt
            self.strategy, self.waypoint = BehaviorStrategy, Wpnt
            self.path_pub = self.create_publisher(BehaviorStrategy, path_topic, 1)

        self.markers = self.lane_markers()
        self.publish_reference()
        self.publish_markers()
        # RViz subscribes volatile by default and would never see a marker published once
        self.create_timer(1.0, self.publish_markers)
        self.create_timer(1.0 / rate, self.tick)
        self.get_logger().info(f'{name}: {self.lanes.count} lanes, raceline {self.lanes.base.length:.1f} m')

    def on_parameters(self, parameters):
        for q in parameters:
            group, _, key = q.name.partition('.')
            if group in self.config and key:
                if not q.value > 0.0:
                    return SetParametersResult(successful=False, reason=f'{q.name} must be positive')
                setattr(self.config[group], key, float(q.value))
        return SetParametersResult(successful=True)

    def on_ff_state(self, m):
        scale = json.loads(m.data).get('speed_scale', self.scale)
        if 0.05 <= scale <= 1.0:
            self.scale, self.scale_time = scale, time.monotonic()

    def on_speeds(self, m):
        data = json.loads(m.data)
        # read_line() leaves out a last point that repeats the first one
        speeds = np.array(data['speeds'], float)[:, :self.lanes.base.n]
        if data['raceline_sha256'] != self.lanes.sha256 or speeds.shape != self.lanes.v.shape:
            self.get_logger().error('speeds for another map or other lanes: ignored', throttle_duration_sec=5.0)
            return
        self.machine.offer_speeds(speeds, data['limits'])
        self.estimate = data['estimate']

    def on_speed_reset(self, _):
        if self.odom is not None and abs(self.odom.twist.twist.linear.x) > 0.2:
            return
        speeds, limits = self.file_speeds
        self.machine.offer_speeds(speeds.copy(), dict(limits))
        self.estimate = None

    def on_odom(self, m):
        self.odom = m
        x, y = m.pose.pose.position.x, m.pose.pose.position.y
        if self.last is not None and math.hypot(x - self.last[0], y - self.last[1]) < 0.5:     # not a new start pose
            self.driven += math.hypot(x - self.last[0], y - self.last[1])
        self.last = x, y

    def car(self):
        p, q = self.odom.pose.pose.position, self.odom.pose.pose.orientation
        return p.x, p.y, math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))

    def on_obstacles(self, m):
        self.remember(m.header.frame_id, [(q.position.x, q.position.y) for q in m.poses])

    def on_circles(self, m):
        self.remember(m.header.frame_id, [(x, y, d / 2.0) for x, y, d in zip(m.x, m.y, m.diameter)])

    def on_cloud(self, name, m):
        if m.header.frame_id != 'map':
            self.get_logger().error(f'{name}: frame {m.header.frame_id}, not map: ignored', throttle_duration_sec=5.0)
            return
        at = {f.name: f.offset for f in m.fields}
        self.clouds[name] = circles(cloud_xy(m.data, m.point_step, (at['x'], at['y']), m.is_bigendian))
        self.cloud_time = time.monotonic()

    def on_visible(self, m):
        self.sightings.update([(o.x_m, o.y_m, 0.5 * o.size) for o in m.obstacles if o.is_visible], self.driven)
        self.visible_time = time.monotonic()

    def cloud_obstacles(self):
        """Obstacles of the clouds; those the map only remembers from the last lap wait until they are seen."""
        known = time.monotonic() - self.visible_time < 1.0
        found = [o for name, all_ in self.clouds.items()
                 for o in (self.sightings.filter(all_) if known and name == self.kept_cloud else all_)]
        return widen(found, self.min_radius, self.lanes.field)

    def check_clouds(self):
        if self.cloud_time is None:
            self.get_logger().warning('no obstacle map yet: nothing is avoided', throttle_duration_sec=10.0)
        elif time.monotonic() - self.cloud_time > 1.0:
            self.get_logger().warning('the obstacle map is silent: its last obstacles are kept',
                                      throttle_duration_sec=10.0)

    def remember(self, frame, points):
        if self.odom is None or frame not in ('', 'map'):
            return
        self.memory.update(points, self.get_clock().now().nanoseconds * 1e-9, self.car())

    def avoid_obstacles(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        if 0.0 <= now - self.planned < self.replan_period:
            return
        self.planned = now
        start = time.perf_counter()
        obstacles = self.memory.obstacles(now, self.car()) + self.cloud_obstacles()
        self.machine.set_obstacles(obstacles)
        event = self.machine.avoid(abs(self.odom.twist.twist.linear.x), self.scale)
        if event:
            taken = 1e3 * (time.perf_counter() - start)
            self.get_logger().info(f'{event} ({abs(self.odom.twist.twist.linear.x):.1f} m/s, planned in {taken:.0f} ms)')
            self.maneuver_pub.publish(String(data=self.machine.maneuver))

    def position(self):
        """(s, d) of the car now, or None without fresh odometry."""
        if self.odom is None:
            return None
        stamp = self.odom.header.stamp
        age = self.get_clock().now().nanoseconds * 1e-9 - (stamp.sec + 1e-9 * stamp.nanosec)
        if abs(age) > self.odom_timeout:
            return None
        x, y = self.odom.pose.pose.position.x, self.odom.pose.pose.position.y
        if not math.isfinite(x + y):
            return None
        # the pose is that of the scan; at 4 m/s the car is 0.15 m farther by now
        moved = self.odom.twist.twist.linear.x * max(age, 0.0)
        yaw = self.car()[2]
        x, y = x + moved * math.cos(yaw), y + moved * math.sin(yaw)
        base = self.lanes.base
        if self.index is not None:
            s, d, index = base.project(x, y, self.index)
            foot = base.xy[index] + d * base.normal[index]
            if (math.hypot(x - foot[0], y - foot[1]) < 0.5
                    and self.lanes.lower[index] - 0.5 < d < self.lanes.upper[index] + 0.5):
                self.index = index
                return s, d
        s, d, self.index = base.project(x, y, d_min=self.lanes.lower, d_max=self.lanes.upper)
        return s, d

    def on_request(self, m):
        position = self.position()
        if position is None:
            self.get_logger().warning(f'request {m.data} ignored: no fresh odometry')
            return
        if self.machine.update(*position, self.car()[2]):
            self.get_logger().info(f'-> {self.machine.state}')
        before = self.machine.state
        accepted, reason = self.machine.request(int(m.data), abs(self.odom.twist.twist.linear.x), self.scale)
        if accepted:
            self.get_logger().info(f'{before} -> {reason} (target {m.data})')
            self.publish_reference()
        else:
            self.get_logger().warning(f'request {m.data} ignored: {reason}')

    def tick(self):
        position = self.position()
        if time.monotonic() - self.scale_time > 3.0:    # ff reports once a second; another controller runs now
            self.scale = self.default_scale
        if position is not None and self.machine.update(*position, self.car()[2]):
            self.get_logger().info(f'-> {self.machine.state} (error {self.machine.error:+.2f} m)')
        if position is not None and self.avoid:
            self.avoid_obstacles()
        if self.machine.revision != self.sent:
            self.publish_reference()
        self.publish_state(position)
        if self.path_pub is not None and position is not None:
            self.publish_path(position[0])

    def publish_state(self, position):
        values = {'state': self.machine.state, 'position_valid': position is not None,
                  'current_lane': self.machine.current_lane, 'target_line': self.machine.target}
        if position is not None:
            values.update(s=float(position[0]), d=float(position[1]), error=float(self.machine.error))
        self.status_pub.publish(String(data=json.dumps(
            {**values, 'maneuver': self.machine.maneuver, 'speed_fit': self.estimate})))
        if self.state_pub is None:
            return
        m = LaneState(**values)
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = 'map'
        self.state_pub.publish(m)

    def publish_path(self, s):
        m = self.strategy()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = 'map'
        m.state = self.machine.state
        m.local_wpnts = [self.waypoints[i] for i in stations_ahead(self.lanes.base, s, self.path_length)]
        self.path_pub.publish(m)

    def publish_reference(self):
        machine, lanes = self.machine, self.lanes
        d, xy = machine.reference.d, lanes.base.points(machine.reference.d)
        if self.reference_pub is not None:
            m = ReferenceLine()
            m.header.stamp = self.get_clock().now().to_msg()
            m.header.frame_id = 'map'
            m.name = machine.state
            m.x, m.y = xy[:, 0].tolist(), xy[:, 1].tolist()
            m.speed = machine.reference.v.tolist()
            m.d_left = np.maximum(lanes.wall_left - d, 0.0).tolist()
            m.d_right = np.maximum(lanes.wall_right + d, 0.0).tolist()
            self.reference_pub.publish(m)
        if self.path_pub is not None:
            columns = {k: v.tolist() for k, v in path_columns(lanes, machine.reference).items()}
            self.waypoints = [self.waypoint(id=i, **{k: v[i] for k, v in columns.items()})
                              for i in range(lanes.base.n)]
        self.active = self.strip('active', 0, xy, (1.0, 1.0, 0.0), 0.05, 0.04)
        self.active_pub.publish(self.active)
        self.sent = machine.revision

    def publish_markers(self):
        self.lanes_pub.publish(self.markers)
        self.active_pub.publish(self.active)

    def strip(self, namespace, number, xy, color, width, z):
        m = Marker()
        m.header.frame_id = 'map'
        m.ns, m.id, m.type = namespace, number, Marker.LINE_STRIP
        m.pose.orientation.w = 1.0
        m.scale.x = width
        m.color.r, m.color.g, m.color.b = color
        m.color.a = 0.9
        m.points = [Point(x=float(x), y=float(y), z=z) for x, y in np.vstack([xy, xy[:1]])]
        return m

    def lane_markers(self):
        base, out = self.lanes.base, MarkerArray()
        for i in range(self.lanes.count + 1):
            color = COLORS[i % len(COLORS)]
            xy = base.points(self.lanes.d[i])
            out.markers.append(self.strip('lanes', i, xy, color, 0.02, 0.02))
            if i:
                label = Marker()
                label.header.frame_id = 'map'
                label.ns, label.id, label.type = 'lane_labels', i, Marker.TEXT_VIEW_FACING
                label.pose.orientation.w = 1.0
                # where the lanes are widest apart the numbers do not overlap
                k = int(np.argmax(self.lanes.upper - self.lanes.lower))
                label.pose.position.x, label.pose.position.y = float(xy[k, 0]), float(xy[k, 1])
                label.pose.position.z = 0.1
                label.scale.z = 0.15
                label.color.r, label.color.g, label.color.b = color
                label.color.a = 1.0
                label.text = str(i)
                out.markers.append(label)
        return out


def main():
    rclpy.init()
    node = LaneChanger()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
