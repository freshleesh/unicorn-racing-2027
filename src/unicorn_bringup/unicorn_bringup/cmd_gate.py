"""Command gate between any driving source and the VESC.

/drive (AckermannDriveStamped) -> clamp speed/steering -> /vesc/ackermann_cmd at a fixed rate.
If no /drive message arrives within `timeout` seconds, it sends speed 0 and steering 0.
"""
import math

import rclpy
from ackermann_msgs.msg import AckermannDriveStamped
from rclpy.node import Node


class CmdGate(Node):
    def __init__(self):
        super().__init__('cmd_gate')
        self.max_speed = float(self.declare_parameter('max_speed', 3.0).value)
        self.max_steering = float(self.declare_parameter('max_steering', 0.31).value)
        self.timeout = float(self.declare_parameter('timeout', 0.25).value)
        rate = float(self.declare_parameter('rate', 50.0).value)

        self.last_cmd = None
        self.last_stamp = None
        self.timed_out = True

        self.pub = self.create_publisher(AckermannDriveStamped, '/vesc/ackermann_cmd', 10)
        self.create_subscription(AckermannDriveStamped, '/drive', self.drive_cb, 10)
        self.create_timer(1.0 / rate, self.tick)
        self.get_logger().info(
            f'/drive -> /vesc/ackermann_cmd | max_speed {self.max_speed} m/s, '
            f'max_steering {self.max_steering} rad, timeout {self.timeout} s')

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

        fresh = (self.last_stamp is not None and
                 (self.get_clock().now() - self.last_stamp).nanoseconds * 1e-9 < self.timeout)
        if fresh:
            if self.timed_out:
                self.get_logger().info('/drive active')
            self.timed_out = False
            d = self.last_cmd.drive
            out.drive.speed = max(-self.max_speed, min(self.max_speed, d.speed))
            out.drive.steering_angle = max(-self.max_steering,
                                           min(self.max_steering, d.steering_angle))
        else:
            if not self.timed_out and self.last_stamp is not None:
                self.get_logger().warn('/drive timeout -> stopping')
            self.timed_out = True
            # speed 0, steering 0 (message defaults)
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
