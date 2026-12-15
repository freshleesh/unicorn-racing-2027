#!/usr/bin/env python3
"""Stand-in for locest in the simulator: /locest/odometry and TF map -> base_link from the true pose plus the error model of localization_model.py."""
import math

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rosgraph_msgs.msg import Clock
from std_msgs.msg import Empty
from tf2_ros import TransformBroadcaster

from localization_model import Faults, Model, parse_events, preset


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Emulator(Node):
    def __init__(self):
        super().__init__('localization_emulator')
        p = self.declare_parameter
        source = p('source_topic', '/sim/odom_truth').value
        output = p('output_topic', '/locest/odometry').value
        self.publish_tf = bool(p('publish_tf', True).value)
        # correlated error: a preset, and single values that replace it (< 0: keep)
        name = p('preset', 'moderate').value
        bias = preset(name)
        for key, parameter, unit in (('bias_lat', 'bias_lat_std', 1.0),
                                     ('bias_long', 'bias_long_std', 1.0),
                                     ('bias_yaw', 'bias_yaw_std_deg', math.pi / 180.0),
                                     ('bias_tau', 'bias_tau', 1.0)):
            value = float(p(parameter, -1.0).value)
            if value >= 0.0:
                bias[key] = value * unit
        seed = int(p('seed', 1).value)
        self.get_logger().info(
            f'localization emulator: preset {name} seed {seed} bias_lat {bias["bias_lat"]:.4f} m '
            f'bias_long {bias["bias_long"]:.4f} m bias_yaw {math.degrees(bias["bias_yaw"]):.3f} deg '
            f'tau {bias["bias_tau"]:.2f} s')
        self.model = Model(
            **bias,
            rate=float(p('rate', 40.0).value), delay_base=float(p('delay_base', 0.012).value),
            delay_exp=float(p('delay_exp', 0.004).value),
            delay_max=float(p('delay_max', 0.06).value),
            noise_xy=float(p('noise_xy', 0.02).value),
            noise_yaw=math.radians(float(p('noise_yaw_deg', 0.2).value)),
            faults=Faults(parse_events(p('dropouts', '').value, 2),
                          parse_events(p('jumps', '').value, 3, 5)),
            seed=seed)
        self.noise_xy, self.noise_yaw = self.model.noise_xy, self.model.noise_yaw
        self.pub = self.create_publisher(Odometry, output, 50)
        self.tf = TransformBroadcaster(self)
        self.queue = []
        self.create_subscription(Odometry, source, self.on_odom, 200)
        self.create_subscription(Empty, '/sim/relocated', lambda _: self.queue.clear(), 5)
        self.create_subscription(Clock, '/clock', self.on_clock, 200)

    def on_odom(self, truth):
        stamp, pose = truth.header.stamp, truth.pose.pose
        out = self.model.sample(stamp.sec + 1e-9 * stamp.nanosec, pose.position.x,
                                pose.position.y, yaw_of(pose.orientation), truth.twist.twist.linear.x)
        if out is None:
            return
        m = Odometry()
        m.header.stamp = stamp
        m.header.frame_id = 'map'
        m.child_frame_id = 'base_link'
        m.pose.pose.position.x, m.pose.pose.position.y = float(out.x), float(out.y)
        m.pose.pose.orientation.z = math.sin(out.yaw / 2)
        m.pose.pose.orientation.w = math.cos(out.yaw / 2)
        m.pose.covariance[0] = m.pose.covariance[7] = self.noise_xy ** 2 + self.model.bias_sigma[1] ** 2
        m.pose.covariance[35] = self.noise_yaw ** 2 + self.model.bias_sigma[2] ** 2
        m.twist.twist.linear.x = truth.twist.twist.linear.x
        m.twist.twist.angular.z = truth.twist.twist.angular.z
        self.queue.append((out.publish_at, m))

    def on_clock(self, c):
        now = c.clock.sec + 1e-9 * c.clock.nanosec
        while self.queue and self.queue[0][0] <= now + 1e-6:
            m = self.queue.pop(0)[1]
            self.pub.publish(m)
            if self.publish_tf:
                t = TransformStamped()
                t.header = m.header
                t.child_frame_id = m.child_frame_id
                t.transform.translation.x = m.pose.pose.position.x
                t.transform.translation.y = m.pose.pose.position.y
                t.transform.rotation = m.pose.pose.orientation
                self.tf.sendTransform(t)


def main():
    rclpy.init()
    try:
        rclpy.spin(Emulator())
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
