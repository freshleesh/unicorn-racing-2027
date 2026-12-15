#!/usr/bin/env python3
"""Record a closed-loop run and judge it."""
import argparse
import collections
import json
import math
import os
import sys
import time

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rosgraph_msgs.msg import Clock
from scipy.ndimage import distance_transform_edt
from visualization_msgs.msg import Marker, MarkerArray

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import sim_common  # noqa: E402
from eval_geometry import (CAR_CENTRE, CAR_LENGTH, CAR_WIDTH,  # noqa: E402
                           box_corners, car_corners, circle_gap, crossing_times, rect_gap, stalls)
from unicorn_mppi_msgs.msg import GtState, MppiDiagnostics  # noqa: E402


def outline(length, width, centre_x, step=0.02):
    """Points on the car's rectangle, in the base_link frame."""
    xs = np.arange(-length / 2, length / 2 + 1e-9, step) + centre_x
    ys = np.arange(-width / 2, width / 2 + 1e-9, step)
    pts = [(x, -width / 2) for x in xs] + [(x, width / 2) for x in xs]
    pts += [(xs[0], y) for y in ys] + [(xs[-1], y) for y in ys]
    return np.array(pts)


def seconds(stamp):
    return stamp.sec + 1e-9 * stamp.nanosec


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Recorder(Node):
    def __init__(self, grid, pose_topic, estimate_topic, localization_topic=''):
        super().__init__('run_recorder')
        self.grid = grid
        self.sim_time = None
        self.pose, self.estimate, self.localization, self.gt, self.diag = [], [], [], [], []
        self.obstacles = {}
        self.create_subscription(Odometry, pose_topic, self.on_odom, 200)
        if estimate_topic:
            self.create_subscription(Odometry, estimate_topic, self.on_estimate, 200)
        if localization_topic:
            self.create_subscription(Odometry, localization_topic, self.on_localization, 200)
        self.create_subscription(Clock, '/clock', self.on_clock, 10)
        self.create_subscription(MarkerArray, '/sim/obstacles/markers', self.on_obstacles, 5)
        self.create_subscription(GtState, '/sim/gt_state', self.on_gt, 200)
        self.create_subscription(MppiDiagnostics, '/mppi/diagnostics', self.diag.append, 200)

    def clear(self):
        for buffer in (self.pose, self.estimate, self.localization, self.gt, self.diag):
            buffer.clear()

    def on_obstacles(self, m):
        for k in m.markers:
            if k.action != Marker.ADD:
                continue
            p = k.pose.position
            if k.type == Marker.CYLINDER:
                self.obstacles[(k.id, round(p.x, 3), round(p.y, 3))] = ('circle', p.x, p.y, k.scale.x / 2)
            else:
                yaw = yaw_of(k.pose.orientation)
                self.obstacles[(k.id, round(p.x, 3), round(p.y, 3))] = (
                    'box', box_corners(p.x, p.y, yaw, k.scale.x, k.scale.y))

    def on_gt(self, m):
        self.gt.append((m.v_x, m.v_y, m.a_y, m.beta, seconds(m.header.stamp), m.yaw_rate))

    def on_clock(self, m):
        self.sim_time = seconds(m.clock)

    def on_odom(self, m):
        p = m.pose.pose
        self.pose.append((seconds(m.header.stamp), p.position.x, p.position.y,
                          yaw_of(p.orientation), m.twist.twist.linear.x, time.monotonic()))

    def on_estimate(self, m):
        self.estimate.append(self.sample(m))

    def on_localization(self, m):
        self.localization.append(self.sample(m))

    @staticmethod
    def sample(m):
        p = m.pose.pose
        return (seconds(m.header.stamp), p.position.x, p.position.y, yaw_of(p.orientation))

    def clearance(self, poses):
        dist, res, ox, oy = self.grid
        footprint = outline(CAR_LENGTH, CAR_WIDTH, CAR_CENTRE)
        out = np.empty(len(poses))
        for a in range(0, len(poses), 2000):
            part = poses[a:a + 2000]
            c, s = np.cos(part[:, 3])[:, None], np.sin(part[:, 3])[:, None]
            fx, fy = footprint[:, 0][None, :], footprint[:, 1][None, :]
            wx = part[:, 1][:, None] + c * fx - s * fy
            wy = part[:, 2][:, None] + s * fx + c * fy
            col = np.clip(((wx - ox) / res).astype(int), 0, dist.shape[1] - 1)
            row = np.clip(((wy - oy) / res).astype(int), 0, dist.shape[0] - 1)
            out[a:a + 2000] = dist[row, col].min(axis=1)
        return out


def events(flags):
    flags = flags.astype(int)
    return int((np.diff(flags) == 1).sum() + (flags[0] if len(flags) else 0))


def percentiles(values):
    v = np.asarray(values, float)
    return {'median': float(np.median(v)), 'p99': float(np.percentile(v, 99)),
            'max': float(v.max())}


def mppi_summary(diag):
    if not diag:
        return None
    reasons = collections.Counter(d.reason for d in diag if not d.valid)
    sources = collections.Counter(int(d.prediction) for d in diag)
    names = diag[-1].term_names
    terms = np.array([d.term_costs for d in diag if len(d.term_costs) == len(names)])
    return {'cycles': len(diag), 'braking_cycles': int(sum(reasons.values())),
            'braking_reasons': dict(reasons),
            'solve_ms': percentiles([d.solve_ms for d in diag if d.solve_ms > 0] or [0]),
            'ess_ratio_median': float(np.median([d.ess_ratio for d in diag])),
            'odom_age_ms': percentiles([1000 * d.odom_age for d in diag]),
            'prediction': {'none': sources[0], 'gp': sources[1], 'fallback': sources[2]},
            'obstacle_cycles': int(sum(d.obstacle_count > 0 for d in diag)),
            'obstacle_count_max': int(max(d.obstacle_count for d in diag)),
            'term_cost_mean': {n: float(x) for n, x in zip(names, terms.mean(axis=0))}
            if len(terms) else {}}


def frenet_of(p, raceline):
    """(t, s, lateral offset to the raceline, speed) of each pose; positive lateral = left."""
    xy, psi = raceline['xy'], raceline['psi']
    out = np.empty((len(p), 4))
    for a in range(0, len(p), 1000):
        part = p[a:a + 1000]
        k = np.argmin((part[:, 1][:, None] - xy[:, 0][None]) ** 2
                      + (part[:, 2][:, None] - xy[:, 1][None]) ** 2, axis=1)
        d = -(part[:, 1] - xy[k, 0]) * np.sin(psi[k]) + (part[:, 2] - xy[k, 1]) * np.cos(psi[k])
        out[a:a + 1000] = np.column_stack([part[:, 0], raceline['s'][k], d, part[:, 4]])
    return out


def pose_error(samples, t, p):
    """Error of a pose stream against the truth p (columns t, x, y, yaw, speed) while the car moves faster than 1 m/s; lateral and along are in the truth heading frame."""
    if len(samples) <= 10:
        return None
    e = np.array(samples)
    k = np.clip(np.searchsorted(t, e[:, 0]), 1, len(t) - 1)
    w = (e[:, 0] - t[k - 1]) / np.maximum(t[k] - t[k - 1], 1e-9)
    tx = p[k - 1, 1] + w * (p[k, 1] - p[k - 1, 1])
    ty = p[k - 1, 2] + w * (p[k, 2] - p[k - 1, 2])
    yaw_t = p[k - 1, 3] + w * np.angle(np.exp(1j * (p[k, 3] - p[k - 1, 3])))
    dx, dy = e[:, 1] - tx, e[:, 2] - ty
    lateral = -np.sin(yaw_t) * dx + np.cos(yaw_t) * dy
    along = np.cos(yaw_t) * dx + np.sin(yaw_t) * dy
    yaw_error = np.degrees(np.angle(np.exp(1j * (e[:, 3] - yaw_t))))
    moving = np.interp(e[:, 0], t, np.abs(p[:, 4])) > 1.0
    if not moving.any():
        return None
    return {'lateral_rms_m': float(np.sqrt(np.mean(lateral[moving] ** 2))),
            'lateral_p95_m': float(np.percentile(np.abs(lateral[moving]), 95)),
            'along_rms_m': float(np.sqrt(np.mean(along[moving] ** 2))),
            'yaw_rms_deg': float(np.sqrt(np.mean(yaw_error[moving] ** 2))),
            'yaw_p95_deg': float(np.percentile(np.abs(yaw_error[moving]), 95))}


def summarise(rec, line, raceline):
    p = np.array(rec.pose)
    if len(p) < 10:
        return {'error': f'too little data: odom={len(p)}'}
    f = frenet_of(p, raceline)
    t = p[:, 0]
    out = {'duration_s': float(t[-1] - t[0]), 'duration_wall_s': float(p[-1, 5] - p[0, 5]),
           'stamps': 'sim' if t[0] < 1e8 else 'wall'}
    if out['stamps'] == 'sim':
        out['real_time_factor'] = out['duration_s'] / out['duration_wall_s']
    out['odom_rate_hz'] = float((len(p) - 1) / out['duration_s'])
    step = np.hypot(np.diff(p[:, 1]), np.diff(p[:, 2]))
    out['pose_jumps'] = int((step > 0.5).sum())
    out['distance_m'] = float(step[step <= 0.5].sum())
    out['speed_mean'] = float(np.abs(p[:, 4]).mean())
    out['speed_max'] = float(np.abs(p[:, 4]).max())

    laps = []
    crossings = crossing_times(t, p[:, 1], p[:, 2], line)
    for a, b in zip(crossings[:-1], crossings[1:]):
        inside = (f[:, 0] >= a) & (f[:, 0] < b)
        jumped = bool((step[(t[:-1] >= a) & (t[:-1] < b)] > 0.5).any())
        distance = float(step[(t[:-1] >= a) & (t[:-1] < b)].sum())
        laps.append({'time_s': b - a, 'distance_m': distance, 'contains_jump': jumped,
                     'lat_err_mean': float(np.abs(f[inside, 2]).mean()),
                     'lat_err_max': float(np.abs(f[inside, 2]).max())})
    out['laps'] = laps
    # a full lap, not a shortcut across the start line
    clean = [lap['time_s'] for lap in laps
             if not lap['contains_jump'] and lap['distance_m'] > 0.8 * raceline['length']]
    if clean:
        out['lap_time_s'] = {'count': len(clean), 'median': float(np.median(clean)),
                             'min': float(min(clean)), 'max': float(max(clean))}
    out['lat_err_mean'] = float(np.abs(f[:, 2]).mean())
    out['lat_err_p95'] = float(np.percentile(np.abs(f[:, 2]), 95))
    out['lat_err_max'] = float(np.abs(f[:, 2]).max())
    count, total = stalls(t, p[:, 4])
    out['stalls'] = {'count': count, 'total_s': total}

    if len(rec.gt) > 10:
        g = np.array(rec.gt)
        speed = np.hypot(g[:, 0], g[:, 1])
        moving = speed > 1.0
        out['gt'] = {'speed_mean': float(speed.mean()), 'speed_max': float(speed.max()),
                     'abs_ay_p99': float(np.percentile(np.abs(g[:, 2]), 99)),
                     'abs_beta_p99_rad': float(np.percentile(np.abs(g[moving, 3]), 99)),
                     'abs_beta_max_rad': float(np.abs(g[moving, 3]).max())}
    if rec.grid is not None:
        cl = rec.clearance(p)
        hit = cl <= 0.0
        touch = cl <= rec.grid[1] * 1.01
        out['wall'] = {'min_clearance_m': float(cl.min()), 'contact_events': events(hit),
                       'contact_samples': int(hit.sum()), 'touch_events': events(touch),
                       'touch_samples': int(touch.sum())}
    if rec.obstacles:
        gaps = np.full(len(p), 10.0)
        for kind, *shape in rec.obstacles.values():
            centre = shape[:2] if kind == 'circle' else shape[0].mean(axis=0)
            near = np.hypot(p[:, 1] - centre[0], p[:, 2] - centre[1]) < 1.5
            for i in np.nonzero(near)[0]:
                car = car_corners(p[i, 1], p[i, 2], p[i, 3])
                gap = circle_gap(car, *shape) if kind == 'circle' else rect_gap(car, shape[0])
                gaps[i] = min(gaps[i], gap)
        out['obstacle'] = {'count': len(rec.obstacles), 'min_gap_m': float(gaps.min()),
                           'contact_events': events(gaps <= 0.0)}
    for key, samples in (('estimate_error', rec.estimate), ('localization_error', rec.localization)):
        stats = pose_error(samples, t, p)
        if stats:
            out[key] = stats
    summary = mppi_summary(rec.diag)
    if summary:
        out['mppi'] = summary
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--map', required=True, help='map name under $UNICORN_WS/maps')
    ap.add_argument('--pose-topic', default='/sim/odom_truth')
    ap.add_argument('--estimate-topic', default='/state_estimator/odom', help='compared with the truth; empty = skip')
    ap.add_argument('--localization-topic', default='/locest/odometry', help='the localization input, compared the same way; empty = skip')
    ap.add_argument('--duration', type=float, default=120.0, help='wall seconds')
    ap.add_argument('--duration-sim', type=float, default=0.0,
                    help='stamp seconds of driving to record (overrides --duration)')
    ap.add_argument('--laps', type=int, default=0, help='stop after this many full laps')
    ap.add_argument('--out', default='baseline.json')
    ap.add_argument('--start-timeout', type=float, default=180.0)
    ap.add_argument('--no-wait', action='store_true',
                    help='record from the first sample instead of from the first motion')
    args, _ = ap.parse_known_args()

    raceline = sim_common.load_raceline(args.map)
    map_dir = sim_common.map_dir(args.map)
    occupied, res, ox, oy = sim_common.load_grid(args.map)
    grid = (distance_transform_edt(~occupied) * res, res, ox, oy)
    rclpy.init()
    rec = Recorder(grid, args.pose_topic, args.estimate_topic, args.localization_topic)
    t0 = time.monotonic()
    first_stamp = None
    while not (rec.pose and (args.no_wait or abs(rec.pose[-1][4]) > 0.3)):
        rclpy.spin_once(rec, timeout_sec=0.1)
        if rec.pose and first_stamp is None:
            first_stamp = rec.pose[0][0]
        if time.monotonic() - t0 > args.start_timeout:
            print(f'car never moved (odom={len(rec.pose)})')
            break
    started_after = (rec.pose[-1][0] - first_stamp) if rec.pose else None
    rec.clear()
    t0 = time.monotonic()
    state = {'checked': 0.0, 'last_len': 0, 'progress': time.monotonic()}

    def running():
        now = time.monotonic()
        if len(rec.pose) != state['last_len']:
            state['last_len'], state['progress'] = len(rec.pose), now
        if now - state['progress'] > 60.0:
            return False
        if len(rec.pose) < 2:
            return True
        span = rec.pose[-1][0] - rec.pose[0][0]
        if args.laps:
            if now - state['checked'] > 2.0:
                state['checked'] = now
                a = np.array(rec.pose)
                if len(crossing_times(a[:, 0], a[:, 1], a[:, 2], raceline['line'])) > args.laps:
                    return False
            return span < (args.duration_sim or 20.0 * args.laps)
        if args.duration_sim:
            return span < args.duration_sim
        return now - t0 < args.duration

    while running():
        rclpy.spin_once(rec, timeout_sec=0.1)
    out = summarise(rec, raceline['line'], raceline)
    out['started_after_s'] = started_after
    with open(args.out, 'w') as fh:
        json.dump(out, fh, indent=1)
    cycles, used = [], []
    reasons = sorted({d.reason for d in rec.diag})
    for d in rec.diag:
        t = seconds(d.header.stamp)
        cycles.append((t, d.valid, d.solve_ms, d.ess_ratio, d.command_speed, d.command_steer,
                       d.s, d.d, d.prediction, d.collided_ratio, d.retries, reasons.index(d.reason),
                       getattr(d, 'held_s', 0.0), getattr(d, 'failures', 0)))
        flat = list(getattr(d, 'obstacles', []))
        used += [(t, *flat[i:i + 3]) for i in range(0, len(flat), 3)]
    np.savez(args.out.rsplit('.', 1)[0] + '.npz', pose=np.array(rec.pose),
             estimate=np.array(rec.estimate), localization=np.array(rec.localization), mppi=np.array(cycles), obstacles=np.array(used),
             gt=np.array(rec.gt), reasons=np.array(reasons))
    print(json.dumps({k: v for k, v in out.items() if k != 'laps'}, indent=1))
    print('laps [s]:', ' '.join(f"{lap['time_s']:.3f}" for lap in out.get('laps', [])))
    rclpy.shutdown()


if __name__ == '__main__':
    main()
