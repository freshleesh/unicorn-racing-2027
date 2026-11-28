"""Command gate between any driving source and the VESC.

/drive (AckermannDriveStamped) -> clamp speed/steering -> /vesc/ackermann_cmd at a fixed rate.
If no /drive message arrives within `timeout` seconds, it sends speed 0 and steering 0.

Steering limits are per side (left = positive angle, right = negative):
  max_steering_left / max_steering_right  [rad, positive numbers]
  max_steering (legacy) sets both when the per-side values are not given.
All limits and timeout are live-tunable (ros2 param set / RViz SteerLimit panel).

Drive mode (2026-11-23, RViz Joy panel), decided HERE on the car so a WiFi drop can't hand control to the wrong source:
  /cmd_gate/mode (std_msgs/String, latched): "auto" | "manual" | "stop"
    auto    /drive passes (controllers, DriveCmd panel)            <- default at start, as before
    manual  only /drive_manual passes (Joy panel keys); /drive is ignored
    stop    always speed 0 / steering 0
  Each source has its own freshness timeout: in manual, no /drive_manual for `timeout` -> stop.
  /cmd_gate/state (std_msgs/String JSON, 5 Hz): mode, auto_fresh, manual_fresh, last output.
"""
import json
import math

import rclpy
from ackermann_msgs.msg import AckermannDriveStamped
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

MODES = ('auto', 'manual', 'stop')


class CmdGate(Node):
    def __init__(self):
        super().__init__('cmd_gate')
        self.max_speed = float(self.declare_parameter('max_speed', 3.0).value)
        both = float(self.declare_parameter('max_steering', 0.31).value)
        self.max_left = float(self.declare_parameter('max_steering_left', both).value)
        self.max_right = float(self.declare_parameter('max_steering_right', both).value)
        self.timeout = float(self.declare_parameter('timeout', 0.25).value)
        self.add_on_set_parameters_callback(self.on_params)
        rate = float(self.declare_parameter('rate', 50.0).value)

        self.last_cmd = None
        self.last_stamp = None
        self.timed_out = True
        self.mode = str(self.declare_parameter('mode', 'auto').value)
        if self.mode not in MODES:
            self.mode = 'auto'
        self.last_man = None
        self.last_man_stamp = None
        self.last_out = (0.0, 0.0)

        self.pub = self.create_publisher(AckermannDriveStamped, '/vesc/ackermann_cmd', 10)
        self.create_subscription(AckermannDriveStamped, '/drive', self.drive_cb, 10)
        self.create_subscription(AckermannDriveStamped, '/drive_manual', self.manual_cb, 10)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, '/cmd_gate/mode', self.mode_cb, latched)
        self.state_pub = self.create_publisher(String, '/cmd_gate/state', 10)
        self.create_timer(0.2, self.publish_state)
        self.create_timer(1.0 / rate, self.tick)
        self.get_logger().info(
            f'/drive -> /vesc/ackermann_cmd | max_speed {self.max_speed} m/s, '
            f'steering left {self.max_left} / right {self.max_right} rad, timeout {self.timeout} s')

    def on_params(self, params):
        new = {'max_speed': self.max_speed, 'max_steering_left': self.max_left,
               'max_steering_right': self.max_right, 'timeout': self.timeout}
        for p in params:
            if p.name == 'max_steering':
                new['max_steering_left'] = new['max_steering_right'] = float(p.value)
            elif p.name in new:
                new[p.name] = float(p.value)
        if not (0.0 < new['max_steering_left'] <= 0.6 and 0.0 < new['max_steering_right'] <= 0.6):
            return SetParametersResult(successful=False, reason='steering limits must be in (0, 0.6] rad')
        if not (0.0 <= new['max_speed'] <= 15.0 and 0.05 <= new['timeout'] <= 2.0):
            return SetParametersResult(successful=False, reason='max_speed / timeout out of range')
        self.max_speed, self.max_left = new['max_speed'], new['max_steering_left']
        self.max_right, self.timeout = new['max_steering_right'], new['timeout']
        self.get_logger().info(f'limits: speed {self.max_speed}, steering left {self.max_left} / '
                               f'right {self.max_right}, timeout {self.timeout}')
        return SetParametersResult(successful=True)

    def mode_cb(self, msg: String):
        m = msg.data.strip().lower()
        if m not in MODES:
            self.get_logger().warn(f'unknown mode {msg.data!r} ignored')
            return
        if m != self.mode:
            self.get_logger().info(f'mode {self.mode} -> {m}')
        self.mode = m
        self.publish_state()

    def manual_cb(self, msg: AckermannDriveStamped):
        d = msg.drive
        if math.isfinite(d.speed) and math.isfinite(d.steering_angle):
            self.last_man = msg
            self.last_man_stamp = self.get_clock().now()

    def fresh(self, stamp):
        return stamp is not None and (self.get_clock().now() - stamp).nanoseconds * 1e-9 < self.timeout

    def publish_state(self):
        self.state_pub.publish(String(data=json.dumps({
            'mode': self.mode, 'auto_fresh': self.fresh(self.last_stamp), 'manual_fresh': self.fresh(self.last_man_stamp),
            'speed': round(self.last_out[0], 3), 'steering': round(self.last_out[1], 4)})))

    def drive_cb(self, msg: AckermannDriveStamped):
        d = msg.drive
        if not (math.isfinite(d.speed) and math.isfinite(d.steering_angle)):
            self.get_logger().warn('non-finite /drive command ignored', throttle_duration_sec=1.0)
            return
        self.last_cmd = msg
        self.last_stamp = self.get_clock().now()

    def tick(self):
        out = AckermannDriveStamped()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = 'base_link'

        if self.mode == 'manual':
            src, stamp = self.last_man, self.last_man_stamp
        elif self.mode == 'auto':
            src, stamp = self.last_cmd, self.last_stamp
        else:
            src, stamp = None, None
        fresh = self.fresh(stamp)
        if fresh:
            if self.timed_out:
                self.get_logger().info('/drive active')
            self.timed_out = False
            d = src.drive
            out.drive.speed = max(-self.max_speed, min(self.max_speed, d.speed))
            out.drive.steering_angle = max(-self.max_right, min(self.max_left, d.steering_angle))
        else:
            if not self.timed_out and self.last_stamp is not None:
                self.get_logger().warn(f'{self.mode}: no fresh command -> stopping')
            self.timed_out = True
            # speed 0, steering 0 (message defaults)
        self.last_out = (out.drive.speed, out.drive.steering_angle)
        self.pub.publish(out)


def main():
    rclpy.init()
    node = CmdGate()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # Best effort: leave the car with a zero-speed command.
        if rclpy.ok():
            node.pub.publish(AckermannDriveStamped())
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main()
