"""Record /tracked_pose (Cartographer, map frame) to <out>.npy as [t, x, y, yaw] until SIGTERM/INT."""
import math
import signal
import sys

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node

out = sys.argv[1]
rows = []


def cb(m):
    q = m.pose.orientation
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    rows.append([m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m.pose.position.x, m.pose.position.y, yaw])


def save(*_):
    np.save(out, np.array(rows))
    print(f'saved {len(rows)} poses -> {out}')
    sys.exit(0)


signal.signal(signal.SIGTERM, save)
signal.signal(signal.SIGINT, save)
rclpy.init()
n = Node('pose_rec', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
n.create_subscription(PoseStamped, '/tracked_pose', cb, 50)
rclpy.spin(n)
