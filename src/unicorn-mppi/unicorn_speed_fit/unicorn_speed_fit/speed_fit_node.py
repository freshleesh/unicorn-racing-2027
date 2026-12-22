"""Fits the speed profiles of the raceline and the lanes to the acceleration limits the car shows.

    ros2 launch unicorn_speed_fit speed_fit.launch.py map:=<map> maps_root:=<folder>

Publishes speeds only; the controller and the lane changer apply them and keep the last ones when this
node is stopped. The speed_scale of the controller is not touched.
"""
import json
import math
import os
import time

import numpy as np
import rclpy
from ackermann_msgs.msg import AckermannDriveStamped
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Imu
from std_msgs.msg import Empty, Float64MultiArray, Int16MultiArray, String
from tf2_msgs.msg import TFMessage

from unicorn_speed_fit.apply import RESET_TOPIC, TOPIC, encode
from unicorn_speed_fit.estimator import EstimatorConfig, LimitEstimator
from unicorn_speed_fit.profiles import LIMITS, MapProfiles

AUTO = 2        # ELRS arbiter mode; 0 stop, 1 manual


def rotation(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


class SpeedFit(Node):
    def __init__(self):
        super().__init__('speed_fit')
        p = lambda name, value: self.declare_parameter(name, value).value  # noqa: E731
        workspace = os.environ.get('UNICORN_WS', '')
        name, root = p('map', ''), p('maps_root', '') or os.path.join(workspace, 'maps')
        if not name:
            raise RuntimeError('set the map parameter')
        self.profiles = MapProfiles(os.path.join(root, name, 'raceline'), workspace)
        self.probe = p('probe', 1.03)       # the limit shows only when a little more than it is asked for
        self.base = p('base_frame', 'base_link')
        config = EstimatorConfig(**{k: p(f'estimator.{k}', v) for k, v in vars(EstimatorConfig()).items()})
        self.estimator = LimitEstimator(self.profiles.limits, config)
        self.learned = set()                # limits still as in the map's settings are used as they are
        self.held, self.ready = {}, None    # limits of the profiles that a controller kept from an earlier run
        self.start = time.monotonic()
        self.mount = None
        self.speed = self.wheel = None      # (time, value)
        self.auto, self.error, self.last_event = None, [], -math.inf

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(String, TOPIC, latched)
        self.state_pub = self.create_publisher(String, '/speed_fit/state', 10)
        tf = QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                        reliability=ReliabilityPolicy.RELIABLE)
        self.mounts = {}
        self.create_subscription(TFMessage, '/tf_static', self.on_tf, tf)
        self.create_subscription(Odometry, p('odom_topic', '/car_state/odom'), self.on_odom, qos_profile_sensor_data)
        self.create_subscription(Odometry, p('wheel_topic', '/vesc/odom'), self.on_wheel, qos_profile_sensor_data)
        self.create_subscription(Imu, p('imu_topic', '/imu/data'), self.on_imu, qos_profile_sensor_data)
        self.create_subscription(AckermannDriveStamped, p('command_topic', '/vesc/ackermann_cmd'), self.on_command, 10)
        self.arbiter = p('arbiter_topic', '/vesc/arbiter/state')     # empty: always driven by the computer
        if self.arbiter:
            self.create_subscription(Int16MultiArray, self.arbiter, self.on_arbiter, 10)
        self.create_subscription(Float64MultiArray, '/ff/debug', self.on_debug, 10)
        for topic in ('/ff/state', '/lane_changer/status'):
            self.create_subscription(String, topic, self.on_holder, 10)
        self.create_subscription(Empty, RESET_TOPIC, self.on_reset, 10)
        self.create_timer(0.5, self.report)

        slower, faster = self.profiles.file_error()
        if faster > 0.1:
            raise RuntimeError(f'speed_profile.yaml gives speeds up to {faster:.2f} m/s above those of the map files: '
                               f'run speed_profile.py (and make_lanes) again')
        if slower > 0.1:
            self.get_logger().warning(f'speed_profile.yaml gives speeds up to {slower:.2f} m/s below the map files: '
                                      f'the car gets slower at once')
        self.get_logger().info(f'{name}: raceline and {len(self.profiles.lines) - 1} lanes, limits of the map '
                               f'{self.text(self.profiles.limits)}')

    @staticmethod
    def text(limits):
        return ' '.join(f'{k} {limits[k]:.2f}' for k in LIMITS)

    @staticmethod
    def now():
        return time.monotonic()

    def on_tf(self, m):
        for t in m.transforms:
            if t.header.frame_id == self.base:
                self.mounts[t.child_frame_id] = (rotation(t.transform.rotation), t.transform.translation.x)

    def on_odom(self, m):
        self.speed = self.now(), m.twist.twist.linear.x

    def on_wheel(self, m):
        self.wheel = self.now(), m.twist.twist.linear.x

    def on_command(self, m):
        self.estimator.command(self.now(), m.drive.steering_angle, m.drive.speed)

    def on_arbiter(self, m):
        if m.data:
            self.auto = self.now(), m.data[0] == AUTO

    def on_debug(self, m):
        if m.data:
            self.error.append(abs(m.data[0]))
            del self.error[:-500]           # 10 s at 50 Hz

    def on_holder(self, m):
        if self.ready is None:
            held = json.loads(m.data).get('speed_fit')
            if held:
                self.held = {k: min(self.held.get(k, math.inf), float(held[k])) for k in LIMITS}

    def on_reset(self, _):
        if self.speed is not None and abs(self.speed[1]) > 0.2:
            self.get_logger().warning('reset refused: the car is moving')
            return
        self.estimator.reset(self.profiles.limits)
        self.learned.clear()
        self.held, self.ready = {}, True
        self.publish()
        self.get_logger().info(f'back to the limits of the map: {self.text(self.estimator.limits)}')

    def driven(self, now):
        fresh = all(q is not None and now - q[0] < 0.15 for q in (self.speed, self.wheel))
        auto = not self.arbiter or (self.auto is not None and now - self.auto[0] < 0.3 and self.auto[1])
        return fresh and auto and self.ready

    def on_imu(self, m):
        now = self.now()
        mount = self.mounts.get(m.header.frame_id)
        if mount is None or not self.driven(now):
            self.estimator.interrupt()
            return
        turn, self.estimator.config.imu_x = mount
        a, w = m.linear_acceleration, m.angular_velocity
        accel, rate = turn @ [a.x, a.y, a.z], turn @ [w.x, w.y, w.z]
        # the stamp, not the arrival: samples arrive in bursts
        t = m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec
        self.offset = now - t if not hasattr(self, 'offset') else min(self.offset + 1e-4, now - t)
        events = self.estimator.update(t + self.offset, self.speed[1], self.wheel[1], rate[2], accel[0], accel[1])
        for e in events:
            self.learned.add(e.axis)
            self.last_event = now
            self.get_logger().info(f'{e.axis}: {e.value:.2f} m/s^2 {"at the limit" if e.saturated else "held"}, '
                                   f'estimate {e.before:.2f} -> {e.after:.2f}')
        if events:
            self.publish()

    def used(self):
        return {k: v * (self.probe if k in self.learned else 1.0) for k, v in self.estimator.limits.items()}

    def publish(self):
        limits = self.used()
        self.pub.publish(String(data=encode(self.profiles.sha256, self.estimator.limits, limits,
                                            self.profiles.speeds(limits))))

    def report(self):
        now = self.now()
        # /ff/state comes once a second: wait for what the controller still holds before anything is published
        if self.ready is None and now - self.start > 2.5:
            self.ready = True
            if self.held:
                self.estimator.reset(self.held)
                self.learned = {k for k in LIMITS if abs(self.held[k] - self.profiles.limits[k]) > 1e-3}
                self.get_logger().info(f'goes on from the limits in use: {self.text(self.held)}')
            self.publish()
        if not self.driven(now):
            state = 'waiting: not in AUTO or no data'
        elif now - self.last_event < 15.0:
            state = 'learning'
        else:
            state = 'below the limits, nothing to learn'
        self.state_pub.publish(String(data=json.dumps({
            'state': state, 'estimate': {k: round(v, 2) for k, v in self.estimator.limits.items()},
            'counts': self.estimator.counts,
            'error_p95': round(float(np.quantile(self.error, 0.95)), 3) if self.error else None})))


def main():
    rclpy.init()
    node = SpeedFit()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
