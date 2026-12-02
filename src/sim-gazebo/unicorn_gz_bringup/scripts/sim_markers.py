#!/usr/bin/env python3
"""RViz helpers of the simulator: the raceline as a latched Path and the car footprint (true pose and localization pose)."""
import os
import sys

import rclpy
from geometry_msgs.msg import Point32, PolygonStamped
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import sim_common  # noqa: E402
from unicorn_vehicle_params import files  # noqa: E402


class Markers(Node):
    def __init__(self):
        super().__init__('sim_markers')
        name = self.declare_parameter('map', '').value
        car = files.load_vehicle(self.declare_parameter('vehicle', 'SIM').value)
        length, width = car.vehicle['length'], car.vehicle['width_over_wheels']
        centre = car.wheelbase / 2.0
        self.corners = [(centre + sx * length / 2.0, sy * width / 2.0)
                        for sx, sy in ((1, 1), (1, -1), (-1, -1), (-1, 1))]
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        if name:
            line = sim_common.load_raceline(name)
            path = Path()
            path.header.frame_id = 'map'
            for x, y in line['xy']:
                pose = PoseStamped()
                pose.header.frame_id = 'map'
                pose.pose.position.x, pose.pose.position.y = float(x), float(y)
                pose.pose.orientation.w = 1.0
                path.poses.append(pose)
            path.poses.append(path.poses[0])
            self.create_publisher(Path, '/sim/raceline', latched).publish(path)
        self.truth = self.create_publisher(PolygonStamped, '/sim/footprint_truth', 5)
        self.estimate = self.create_publisher(PolygonStamped, '/sim/footprint_estimate', 5)
        self.create_timer(0.1, self.tick)

    def polygon(self, frame):
        m = PolygonStamped()
        m.header.frame_id = frame
        m.header.stamp = self.get_clock().now().to_msg()
        m.polygon.points = [Point32(x=float(x), y=float(y)) for x, y in self.corners]
        return m

    def tick(self):
        self.truth.publish(self.polygon('base_link_truth'))
        self.estimate.publish(self.polygon('base_link'))


def main():
    rclpy.init()
    try:
        rclpy.spin(Markers())
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
