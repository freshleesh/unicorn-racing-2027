#!/usr/bin/env python3
"""Drive the identification maneuvers and mark them in the recording."""
import json
import math
import signal
import sys
import time

from ackermann_msgs.msg import AckermannDriveStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Bool, Float64MultiArray, String
from unicorn_identification import maneuvers as mv
from unicorn_identification import safety as sf
from unicorn_vehicle_params import files
import yaml


class Runner(Node):
    def __init__(self):
        super().__init__('maneuver_runner')
        p = self.declare_parameter
        self.mode = p('mode', 'sim').value
        with open(p('maneuvers', '').value) as handle:
            config = yaml.safe_load(handle)
        wheelbase = files.load_vehicle(p('vehicle', 'CAR').value).wheelbase
        coast_topic = p('coast_topic', '').value
        segments = mv.build_sequence(config, self.mode, wheelbase, coast=bool(coast_topic))
        limits = sf.Limits(**config['limits'][self.mode])
        self.core = sf.RunnerCore(segments, limits, require_autonomous=self.mode == 'car')
        self.auto_start = bool(p('auto_start', False).value)
        self.auto_delay = float(p('auto_start_delay', 3.0).value)
        self.command_pub = self.create_publisher(
            AckermannDriveStamped, p('command_topic', '/drive').value, 10)
        self.coast_pub = self.create_publisher(Bool, coast_topic, 10) if coast_topic else None
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.segment_pub = self.create_publisher(
            String, p('segment_topic', '/ident/segment').value, 100)
        self.meta_pub = self.create_publisher(
            String, p('meta_topic', '/ident/meta').value, latched)
        self.meta = p('meta', '{}').value
        self.estimate = None
        self.dead_reckoning = False
        self.autonomous = None
        self.start_requested = False
        self.fresh_since = None
        self.last_message = ''
        self.exit_code = None
        self.create_subscription(
            Odometry, p('estimate_topic', '/state_estimator/odom').value, self.on_estimate, 20)
        self.create_subscription(
            Float64MultiArray, p('diagnostics_topic', '/state_estimator/diagnostics').value,
            lambda m: setattr(self, 'dead_reckoning', bool(m.data[1])), 10)
        self.create_subscription(
            String, p('mode_topic', '/cmd_gate/mode').value,
            lambda m: setattr(self, 'autonomous', m.data == 'auto'),
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                       reliability=ReliabilityPolicy.RELIABLE))
        self.create_subscription(
            Bool, p('start_topic', '/ident/start').value,
            lambda m: setattr(self, 'start_requested', self.start_requested or m.data), 10)
        self.meta_pub.publish(String(data=self.meta))
        self.get_logger().info(
            f'{self.mode} mode, {len(segments)} segments: '
            + ', '.join(s.name for s in segments) + f'; limits {limits}')
        self.create_timer(0.02, self.tick)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_estimate(self, m):
        q = m.pose.pose.orientation
        self.estimate = sf.Estimate(
            m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec, m.pose.pose.position.x,
            m.pose.pose.position.y, math.atan2(2 * (q.w * q.z + q.x * q.y),
                                               1 - 2 * (q.y * q.y + q.z * q.z)),
            m.twist.twist.linear.x, m.twist.twist.angular.z, False)

    def tick(self):
        t = self.now()
        if t <= 0.0:
            return
        estimate = self.estimate
        if estimate is not None:
            estimate = estimate._replace(dead_reckoning=self.dead_reckoning)
        start = self.start_requested
        if self.auto_start and self.core.state == 'waiting':
            fresh = estimate is not None and t - estimate.stamp < 0.15 and not self.dead_reckoning
            self.fresh_since = (self.fresh_since or t) if fresh else None
            start = start or (self.fresh_since is not None and
                              t - self.fresh_since >= self.auto_delay)
        out = self.core.step(t, estimate=estimate, start=start, autonomous=self.autonomous)
        self.start_requested = False
        for event in out.events:
            self.segment_pub.publish(String(data=json.dumps(event)))
            self.get_logger().info(f'{event["event"]} {event["name"]} {event.get("reason", "")}')
        if out.message != self.last_message and self.core.state == 'waiting':
            self.get_logger().info(out.message)
        self.last_message = out.message
        message = AckermannDriveStamped()
        message.header.stamp = self.get_clock().now().to_msg()
        message.drive.speed = float(out.command.speed)
        message.drive.steering_angle = float(out.command.steer)
        self.command_pub.publish(message)
        if self.coast_pub:
            self.coast_pub.publish(Bool(data=bool(out.command.coast)))
        if out.finished:
            self.exit_code = 0 if self.core.state == 'done' else 1
            raise SystemExit


def interrupted(*_):
    raise KeyboardInterrupt


def main():
    # keep the context alive on SIGINT / SIGTERM: the stop command must still go out
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, interrupted)
    signal.signal(signal.SIGTERM, interrupted)
    node = Runner()
    try:
        rclpy.spin(node)
    except (SystemExit, KeyboardInterrupt):
        pass
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        if node.exit_code is None:
            for event in node.core.abort(node.now(), 'runner interrupted').events:
                node.segment_pub.publish(String(data=json.dumps(event)))
            node.command_pub.publish(AckermannDriveStamped())
            node.exit_code = 1
            time.sleep(0.2)
        code = node.exit_code
        node.destroy_node()
        rclpy.try_shutdown()
    sys.exit(code)


if __name__ == '__main__':
    main()
