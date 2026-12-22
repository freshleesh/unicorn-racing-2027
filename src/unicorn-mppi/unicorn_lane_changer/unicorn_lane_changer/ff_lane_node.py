"""The team ff_controller, unchanged, on the line of /lane_changer/reference instead of a fixed raceline.

Parameters, topics and safety stops are those of unicorn_control/ff_controller.py. Until the first
reference arrives, and in GB_TRACK, it drives the raceline file itself. A reference with speed 0 on it stops the car.
"""
import math

import numpy as np
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile

from unicorn_control.ff_controller import FFNode
from unicorn_control.ff_core import Raceline
from unicorn_lane_changer.geometry import curvature
from unicorn_lane_changer.state_machine import GB_TRACK
from unicorn_mppi_msgs.msg import ReferenceLine


class ReferenceRaceline(Raceline):
    """The team's Raceline from arrays instead of a csv file."""

    closed = True       # read by ur-racestack's version

    def __init__(self, x, y, speed):
        xy = np.column_stack([x, y]).astype(float)
        if len(xy) < 4 or len(speed) != len(xy) or not np.isfinite(np.c_[xy, speed]).all():
            raise ValueError('needs at least 4 finite points')
        self.x, self.y, self.v = xy[:, 0], xy[:, 1], np.asarray(speed, float)
        kappa = curvature(xy)
        # the raceline file has 0.1 mm steps, which second differences turn into point-to-point noise
        self.kappa = (np.roll(kappa, 1) + 2.0 * kappa + np.roll(kappa, -1)) / 4.0
        d = np.roll(xy, -1, axis=0) - xy
        self.seg = np.hypot(d[:, 0], d[:, 1])
        self.psi = np.arctan2(d[:, 1], d[:, 0])
        self.s = np.r_[0.0, np.cumsum(self.seg[:-1])]
        self.length = float(self.seg.sum())
        self.n = len(xy)


class FFLaneNode(FFNode):
    def __init__(self):
        super().__init__()
        self.raceline = self.ctrl.line
        self.v_min_cmd = self.ctrl.v_min_cmd
        self.create_subscription(ReferenceLine, '/lane_changer/reference', self.on_reference,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def on_reference(self, m):
        try:
            line = self.raceline if m.name == GB_TRACK else ReferenceRaceline(m.x, m.y, m.speed)
        except ValueError as error:
            self.get_logger().error(f"reference '{m.name}' rejected ({error}): keeping the last one")
            return
        if hasattr(self, 'global_line'):
            # ur-racestack's version picks its line every cycle: this is its slot for a local plan, which must not
            # expire here because a reference is published only once
            self.path = None if line is self.raceline else (math.inf, line)
        self.ctrl.line = line
        # the controller never commands less than this, so it would creep into the obstacle
        self.ctrl.v_min_cmd = 0.0 if line.v.min() <= 0.0 else self.v_min_cmd
        self.ctrl.hint = None       # an index of the old line
        self.lap_s = None
        self.get_logger().info(f"reference '{m.name}': {line.length:.1f} m")


def main():
    rclpy.init()
    node = FFLaneNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.stop(0.0)
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
