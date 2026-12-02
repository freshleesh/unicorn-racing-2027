#!/usr/bin/env python3
"""RViz "2D Pose Estimate" (/initialpose) moves the simulated car and restarts everything that remembers the old pose.

The real locest also listens to /initialpose, so it restarts at the same pose when it runs in the simulator.
"""
import math

import rclpy
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from rclpy.node import Node
from std_msgs.msg import Empty

RESETS = ('/state_estimator/reset', '/friction_estimator/reset', '/mppi/reset', '/sim/relocated')


class Relocate(Node):
    def __init__(self):
        super().__init__('relocate')
        self.height = float(self.declare_parameter('height', 0.02).value)
        self.relocate = self.create_publisher(PoseStamped, '/sim/relocate', 5)
        self.resets = [self.create_publisher(Empty, topic, 5) for topic in RESETS]
        self.create_subscription(PoseWithCovarianceStamped, '/initialpose', self.on_pose, 5)
        self.pending = None
        self.create_timer(0.1, self.tick)

    def on_pose(self, m):
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.pose = m.pose.pose
        pose.pose.position.z = self.height
        self.relocate.publish(pose)
        yaw = 2.0 * math.atan2(pose.pose.orientation.z, pose.pose.orientation.w)
        self.get_logger().info(
            f'relocating to x {pose.pose.position.x:.2f} y {pose.pose.position.y:.2f} yaw {math.degrees(yaw):.0f} deg')
        self.pending = self.get_clock().now()

    def tick(self):
        if self.pending is None or (self.get_clock().now() - self.pending).nanoseconds < 3e8:
            return
        self.pending = None
        for publisher in self.resets:
            publisher.publish(Empty())


def main():
    rclpy.init()
    try:
        rclpy.spin(Relocate())
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
