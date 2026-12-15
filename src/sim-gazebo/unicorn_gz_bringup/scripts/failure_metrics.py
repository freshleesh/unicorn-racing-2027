#!/usr/bin/env python3
"""Failure-handling metrics of a run_scenario result (<out>.json and <out>.npz): retries, failures, speed drops on straights, deceleration, spin tendency, steering noise."""
import argparse
import json

import numpy as np

import sim_common

STRAIGHT_KAPPA = 0.15      # [1/m] raceline curvature below which a point is a straight
DROP_SIZE = 0.3            # [m/s] a speed loss from the best of the last DROP_WINDOW s that counts as a drop
DROP_WINDOW = 0.5


def smooth(values, n):
    if len(values) <= n:
        return values
    padded = np.pad(values, (n // 2, n - 1 - n // 2), mode='edge')
    return np.convolve(padded, np.ones(n) / n, mode='valid')


def groups(flags):
    edges = np.diff(np.concatenate([[0], flags.astype(int), [0]]))
    return list(zip(np.nonzero(edges == 1)[0], np.nonzero(edges == -1)[0]))


def metrics(path, map_name, skip_s=2.0, scale=0.7):
    data = np.load(path + '.npz')
    result = json.load(open(path + '.json'))
    line = sim_common.load_raceline(map_name)
    kappa = np.abs(np.genfromtxt(sim_common.map_dir(map_name) + '/raceline/raceline.csv', delimiter=',', names=True)['kappa_radpm'])[:len(line['s'])]
    ref = scale * line['vx']

    def free_straight(s):
        """A straight whose reference speed does not fall within the next 1.5 m: a drop there is not planned braking."""
        s = np.mod(s, line['length'])
        i = np.clip(np.searchsorted(line['s'], s), 0, len(kappa) - 1)
        j = np.clip(np.searchsorted(line['s'], np.mod(s + 1.5, line['length'])), 0, len(kappa) - 1)
        return (kappa[i] < STRAIGHT_KAPPA) & (kappa[j] < STRAIGHT_KAPPA) & (ref[j] >= ref[i] - 0.1)

    pose, mppi, gt = data['pose'], data['mppi'], data['gt']
    out = {'lap_s': result.get('lap_time_s', {}).get('median'), 'laps': result.get('lap_time_s', {}).get('count', 0)}
    out['wall_contacts'] = result.get('wall', {}).get('contact_events')
    out['min_clear_mm'] = round(1000 * result['wall']['min_clearance_m']) if 'wall' in result else None
    if not len(mppi):
        return out
    t0 = pose[0, 0] + skip_s
    m = mppi[mppi[:, 0] > t0]
    k_at = lambda s: kappa[np.clip(np.searchsorted(line['s'], np.mod(s, line['length'])), 0, len(kappa) - 1)]
    straight = np.abs(k_at(m[:, 6])) < STRAIGHT_KAPPA
    retries, valid = m[:, 10] > 0, m[:, 1] > 0.5
    reason = data['reasons'][m[:, 11].astype(int)]
    failed = (reason == 'no_solution') | (reason == 'hold_plan') | (reason == 'fail_decel') | (m[:, 12] > 0)
    brake = (~valid) & (reason != 'hold_plan') & (reason != 'fail_decel')
    out['cycles'] = len(m)
    out['retry_straight'], out['retry_corner'] = int((retries & straight).sum()), int((retries & ~straight).sum())
    out['fail_straight'], out['fail_corner'] = int((failed & straight).sum()), int((failed & ~straight).sum())
    out['brake_cycles'] = int(brake.sum())
    out['fail_events'] = len(groups(failed | brake))

    t = pose[:, 0]
    keep = t > t0
    ts, v = t[keep], np.abs(pose[keep, 4])
    s_pose = np.interp(ts, m[:, 0], m[:, 6])
    on_straight = free_straight(s_pose)
    window = max(int(DROP_WINDOW / np.median(np.diff(ts))), 2)
    best = np.array([v[max(0, i - window):i + 1].max() for i in range(len(v))])
    loss = np.where(on_straight, best - v, 0.0)
    drops = groups(loss >= DROP_SIZE)
    out['straight_drops'] = len(drops)
    out['straight_drop_max'] = float(max([loss[a:b].max() for a, b in drops] or [0.0]))
    # deceleration of the car and the steepest fall of the command
    dv = np.gradient(smooth(v, max(int(0.1 / np.median(np.diff(ts))), 3)), ts)
    out['decel_car_max'] = float(max(-dv.min(), 0.0))
    cmd_v, cmd_t = m[:, 4], m[:, 0]
    rate = np.diff(cmd_v) / np.maximum(np.diff(cmd_t), 1e-3)
    ok = np.diff(cmd_t) < 0.2
    out['decel_cmd_max'] = float(max(-rate[ok].min(), 0.0)) if ok.any() else 0.0
    if len(gt):
        g = gt[gt[:, 4] > t0]
        moving = np.hypot(g[:, 0], g[:, 1]) > 1.0
        out['yaw_rate_max'] = float(np.abs(g[moving, 5]).max())
        out['beta_max_deg'] = float(np.degrees(np.abs(g[moving, 3]).max()))
        out['beta_p99_deg'] = float(np.degrees(np.percentile(np.abs(g[moving, 3]), 99)))
    steer = m[:, 5]
    out['steer_rms_straight'] = float(np.sqrt(np.mean(steer[straight] ** 2))) if straight.any() else None
    out['steer_step_straight'] = float(np.mean(np.abs(np.diff(steer[straight])))) if straight.sum() > 2 else None
    out['speed_jitter_straight'] = float(np.std(np.diff(cmd_v[straight]))) if straight.sum() > 2 else None
    out['speed_mean'] = float(v.mean())
    # steering against the kinematic steering of the raceline curvature: lag > 0 = the command comes later
    fresh = m[m[:, 1] > 0.5]
    kappa_signed = np.genfromtxt(sim_common.map_dir(map_name) + '/raceline/raceline.csv', delimiter=',', names=True)['kappa_radpm'][:len(line['s'])]
    ref_steer = np.arctan(0.33 * np.interp(np.mod(fresh[:, 6], line['length']), line['s'], kappa_signed))
    step = np.median(np.diff(fresh[:, 0]))
    best, lag = -2.0, 0.0
    for k in range(-15, 16):
        a, b = (fresh[:, 5][k:], ref_steer[:len(ref_steer) - k]) if k >= 0 else (fresh[:, 5][:k], ref_steer[-k:])
        c = np.corrcoef(a, b)[0, 1]
        if c > best:
            best, lag = c, k * step
    out['steer_lag_ms'] = round(1000 * lag)
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('runs', nargs='+', help='run_scenario --out prefixes')
    ap.add_argument('--map', default='map_1127_1959')
    ap.add_argument('--json', action='store_true')
    ap.add_argument('--scale', type=float, default=0.7, help='reference_speed_scale of the runs')
    args = ap.parse_args()
    rows = [(r.rsplit('/', 1)[-1], metrics(r, args.map, scale=args.scale)) for r in args.runs]
    if args.json:
        print(json.dumps(dict(rows), indent=1))
        return
    keys = sorted({k for _, d in rows for k in d})
    print('%-22s' % 'metric' + ''.join('%16s' % n[-15:] for n, _ in rows))
    for k in keys:
        print('%-22s' % k + ''.join('%16s' % ('-' if d.get(k) is None else ('%.3f' % d[k] if isinstance(d[k], float) else d[k])) for _, d in rows))


if __name__ == '__main__':
    main()
