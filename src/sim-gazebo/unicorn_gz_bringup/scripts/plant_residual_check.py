#!/usr/bin/env python3
"""Does the Gazebo vehicle move only because of the forces the plugin applies?"""
import argparse
import json
import sys

import numpy as np
import rclpy
from ackermann_msgs.msg import AckermannDriveStamped
from rclpy.node import Node
from unicorn_mppi_msgs.msg import GtState


class Check(Node):
    def __init__(self, phases):
        super().__init__('plant_residual_check',
                         parameter_overrides=[rclpy.parameter.Parameter(
                             'use_sim_time', rclpy.Parameter.Type.BOOL, True)])
        self.phases = phases
        self.rows = []
        self.start = None
        self.pub = self.create_publisher(AckermannDriveStamped, '/drive', 10)
        self.create_subscription(GtState, '/sim/gt_state', self.on_state, 500)

    def command_at(self, t):
        for _, speed, duration in self.phases:
            if t < duration:
                return speed, False
            t -= duration
        return None, True

    def on_state(self, m):
        t = m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec
        if self.start is None:
            self.start = t
        self.rows.append((t - self.start, m.v_x, m.v_y, m.yaw_rate, m.a_x, m.a_y,
                          m.wheel_speed))
        speed, done = self.command_at(t - self.start)
        if speed is not None:
            c = AckermannDriveStamped()
            c.header.stamp = m.header.stamp
            c.drive.speed = float(speed)
            self.pub.publish(c)
        if done:
            raise SystemExit


def analyse(rows, phases, settle, block=0.2):
    a = np.array(rows)
    t, vx, vy, r, ax, ay, wheel = a.T
    out, begin = {}, 0.0
    for name, speed, duration in phases:
        lo, hi = begin + settle, begin + duration
        begin = hi
        m = (t >= lo) & (t < hi)
        if m.sum() < 50:
            continue
        res = []
        for left in np.arange(lo, hi - block + 1e-9, block):
            k = np.where((t >= left) & (t < left + block))[0]
            if len(k) < 10:
                continue
            dt = t[k[-1]] - t[k[0]]
            # trapezoid over the block of  v_dot - rotating-frame term - tyre force / m
            fx = np.trapezoid(ax[k] + r[k] * vy[k], t[k])
            fy = np.trapezoid(ay[k] - r[k] * vx[k], t[k])
            res.append(((vx[k[-1]] - vx[k[0]] - fx) / dt, (vy[k[-1]] - vy[k[0]] - fy) / dt))
        res = np.array(res)
        out[name] = {
            'command_speed': speed, 'seconds': float(hi - lo),
            'v_x_mean': float(vx[m].mean()), 'v_x_std': float(vx[m].std()),
            'a_x_mean': float(ax[m].mean()), 'a_x_std': float(ax[m].std()),
            'a_x_max': float(np.abs(ax[m]).max()), 'a_y_max': float(np.abs(ay[m]).max()),
            'yaw_rate_max': float(np.abs(r[m]).max()),
            'repeated_velocity_fraction': float(np.mean(np.diff(vx[m]) == 0.0)),
            'residual_x_rms': float(np.sqrt(np.mean(res[:, 0] ** 2))),
            'residual_y_rms': float(np.sqrt(np.mean(res[:, 1] ** 2))),
            'residual_x_mean': float(res[:, 0].mean()),
            'residual_y_mean': float(res[:, 1].mean())}
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--speeds', default='0.1,0.35,1.0,3.0,5.0')
    ap.add_argument('--still', type=float, default=8.0, help='[sim s] first standstill')
    ap.add_argument('--hold', type=float, default=4.0, help='[sim s] per speed')
    ap.add_argument('--settle', type=float, default=2.0, help='[sim s] ignored at each start')
    ap.add_argument('--still-limit', type=float, default=0.01, help='[m/s^2]')
    ap.add_argument('--json', default='')
    args, ros_args = ap.parse_known_args()
    speeds = [float(s) for s in args.speeds.split(',') if s]
    phases = [('still_no_command', None, args.still)]
    phases += [(f'straight_{s:g}', s, args.hold) for s in speeds]
    phases += [('still_after_stop', 0.0, args.still)]
    rclpy.init(args=ros_args)
    node = Check(phases)
    try:
        rclpy.spin(node)
    except SystemExit:
        pass
    result = analyse(node.rows, phases, args.settle)
    print(f'{"phase":18s} {"v_x":>8s} {"a_x std":>8s} {"a_x max":>8s} {"a_y max":>8s} '
          f'{"resid x":>8s} {"resid y":>8s} {"repeat":>6s}')
    for name, p in result.items():
        print(f'{name:18s} {p["v_x_mean"]:8.4f} {p["a_x_std"]:8.4f} {p["a_x_max"]:8.4f} '
              f'{p["a_y_max"]:8.4f} {p["residual_x_rms"]:8.4f} {p["residual_y_rms"]:8.4f} '
              f'{p["repeated_velocity_fraction"]:6.2f}')
    if args.json:
        with open(args.json, 'w') as f:
            json.dump(result, f, indent=1)
    worst = max((p['a_x_max'] for n, p in result.items() if n.startswith('still')), default=1e9)
    ok = worst <= args.still_limit
    print(f'standstill tyre acceleration max {worst:.4f} m/s^2: {"ok" if ok else "VIBRATING"}')
    node.destroy_node()
    rclpy.try_shutdown()
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
