#!/usr/bin/env python3
"""Inject faults a simulator does not have: a phantom obstacle ahead of the car for a short time.

--phantoms "run_s:ahead_m:lateral_m:duration_s,..." run_s counts from the first motion; the detection is published
on the topic MPPI reads, as the detector would (circles of obstacle_radius).
"""
import argparse
import math

import rclpy
from geometry_msgs.msg import Pose, PoseArray
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rosgraph_msgs.msg import Clock


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Injector(Node):
    def __init__(self, phantoms, topic, rate):
        super().__init__('fault_injector', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
        self.phantoms = phantoms
        self.pub = self.create_publisher(PoseArray, topic, 10)
        self.start = None
        self.pose = None
        self.create_subscription(Odometry, '/sim/odom_truth', self.on_odom, 50)
        self.create_timer(1.0 / rate, self.tick)

    def on_odom(self, m):
        self.pose = (m.pose.pose.position.x, m.pose.pose.position.y, yaw_of(m.pose.pose.orientation))
        if self.start is None and abs(m.twist.twist.linear.x) > 1.0:
            self.start = self.get_clock().now().nanoseconds * 1e-9

    def tick(self):
        if self.start is None or self.pose is None:
            return
        run = self.get_clock().now().nanoseconds * 1e-9 - self.start
        active = [p for p in self.phantoms if p[0] <= run < p[0] + p[3]]
        if not active:
            return
        msg = PoseArray()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        x, y, yaw = self.pose
        for _, ahead, lateral, _ in active:
            pose = Pose()
            pose.position.x = x + ahead * math.cos(yaw) - lateral * math.sin(yaw)
            pose.position.y = y + ahead * math.sin(yaw) + lateral * math.cos(yaw)
            pose.orientation.w = 1.0
            msg.poses.append(pose)
        self.pub.publish(msg)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--phantoms', default='')
    ap.add_argument('--topic', default='/obstacles/poses')
    ap.add_argument('--rate', type=float, default=20.0)
    args, _ = ap.parse_known_args()
    phantoms = [tuple(float(v) for v in item.split(':')) for item in args.phantoms.split(',') if item]
    rclpy.init()
    rclpy.spin(Injector(phantoms, args.topic, args.rate))


if __name__ == '__main__':
    main()
