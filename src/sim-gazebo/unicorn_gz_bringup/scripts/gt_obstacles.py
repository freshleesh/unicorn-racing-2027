#!/usr/bin/env python3
"""Publish the world's static obstacle boxes as obstacle centres (geometry_msgs/PoseArray), the format of /obstacles/poses."""
import os
import sys

import rclpy
from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import Pose, PoseArray
from rclpy.node import Node


class GtObstacles(Node):
    def __init__(self):
        super().__init__('gt_obstacles')
        path = self.declare_parameter('obstacles_yaml', '').value
        map_dir = self.declare_parameter('map_dir', '').value
        sys.path.insert(0, os.path.join(get_package_prefix('unicorn_gz_worlds'),
                                        'lib', 'unicorn_gz_worlds'))
        from map_to_world import obstacle_models
        self.message = PoseArray()
        self.message.header.frame_id = 'map'
        for model in obstacle_models(path, map_dir):
            x, y = map(float, model.find('pose').text.split()[:2])
            self.message.poses.append(Pose())
            self.message.poses[-1].position.x, self.message.poses[-1].position.y = x, y
        self.publisher = self.create_publisher(
            PoseArray, self.declare_parameter('topic', '/sim/gt_obstacles/poses').value, 5)
        self.create_timer(0.1, self.tick)
        self.get_logger().info(f'{len(self.message.poses)} ground-truth obstacle(s)')

    def tick(self):
        self.message.header.stamp = self.get_clock().now().to_msg()
        self.publisher.publish(self.message)


def main():
    rclpy.init()
    try:
        rclpy.spin(GtObstacles())
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
