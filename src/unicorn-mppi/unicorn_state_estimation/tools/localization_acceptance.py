#!/usr/bin/env python3
"""Is a localisation good enough for MPPI on the estimated state?"""
import argparse
import sys

import numpy as np

LIMITS = {'lateral_m': {'rms': 0.028, 'p95': 0.056},
          'yaw_deg': {'rms': 0.39, 'p95': 0.77}}
SINGLE_AXIS = {'lateral_m': {'rms': 0.040, 'p95': 0.079},
               'yaw_deg': {'rms': 1.10, 'p95': 2.21}}


def summary(e):
    e = np.asarray(e)
    a = np.abs(e)
    return {'mean': float(e.mean()), 'rms': float(np.sqrt(np.mean(e ** 2))),
            'p95': float(np.percentile(a, 95)), 'max': float(a.max())}


def errors(reference, candidate, time_offset=0.0, offset_x=0.0, min_speed=1.0):
    t = np.asarray(candidate['t']) + time_offset
    rt = np.asarray(reference['t'])
    ryaw = np.unwrap(reference['yaw'])
    keep = (t >= rt[0]) & (t <= rt[-1])
    keep &= np.interp(t, rt, reference['speed']) > min_speed
    if not keep.any():
        raise ValueError('no pose while the reference drives: check the stamps and topics')
    t = t[keep]
    x, y, yaw = (np.asarray(candidate[n])[keep] for n in ('x', 'y', 'yaw'))
    heading = np.interp(t, rt, ryaw)
    dx = x - (np.interp(t, rt, reference['x']) + offset_x * np.cos(heading))
    dy = y - (np.interp(t, rt, reference['y']) + offset_x * np.sin(heading))
    return {'n': int(keep.sum()),
            'lateral_m': summary(-np.sin(heading) * dx + np.cos(heading) * dy),
            'longitudinal_m': summary(np.cos(heading) * dx + np.sin(heading) * dy),
            'position_m': summary(np.hypot(dx, dy)),
            'yaw_deg': summary(np.degrees(np.angle(np.exp(1j * (yaw - heading)))))}


def best_time_offset(reference, candidate, span=0.15, **kw):
    offsets = np.arange(-span, span + 1e-9, 0.001)
    cost = [errors(reference, candidate, time_offset=o, **kw)['position_m']['rms']
            for o in offsets]
    return float(offsets[int(np.argmin(cost))])


def verdict(result, limits=LIMITS):
    reasons = [f'{key} {stat} {result[key][stat]:.3f} > {limit}'
               for key, wanted in limits.items() for stat, limit in wanted.items()
               if result[key][stat] > limit * 1.0001]
    return not reasons, reasons


def yaw_of(q):
    return np.arctan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def series(messages):
    rows = []
    for _, m in messages:
        t = m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec
        if hasattr(m, 'v_x'):
            rows.append((t, m.x, m.y, m.yaw, m.v_x))
            continue
        pose = m.pose.pose if hasattr(m.pose, 'pose') else m.pose
        speed = m.twist.twist.linear.x if hasattr(m, 'twist') else np.nan
        rows.append((t, pose.position.x, pose.position.y, yaw_of(pose.orientation), speed))
    a = np.array(sorted(rows))
    out = dict(zip(('t', 'x', 'y', 'yaw', 'speed'), a.T))
    if np.isnan(out['speed']).any():
        out['speed'] = np.hypot(np.gradient(out['x'], out['t']), np.gradient(out['y'], out['t']))
    return out


def main():
    from evaluate_sim import read
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('bag')
    ap.add_argument('--pose-topic', required=True)
    ap.add_argument('--reference-topic', default='/sim/gt_state')
    ap.add_argument('--offset-x', type=float, default=0.0)
    ap.add_argument('--time-offset', type=float, default=0.0)
    ap.add_argument('--min-speed', type=float, default=1.0)
    args = ap.parse_args()
    data = read(args.bag, [args.reference_topic, args.pose_topic])
    for topic in (args.reference_topic, args.pose_topic):
        if not data[topic]:
            raise SystemExit(f'{args.bag}: no messages on {topic}')
    reference = series(data[args.reference_topic])
    candidate = series(data[args.pose_topic])
    kw = {'offset_x': args.offset_x, 'min_speed': args.min_speed}
    result = errors(reference, candidate, time_offset=args.time_offset, **kw)
    print(f'{result["n"]} poses while driving, time offset {1000 * args.time_offset:+.0f} ms')
    print(f'{"":16s} {"mean":>8s} {"rms":>8s} {"p95":>8s} {"max":>8s}')
    for key in ('lateral_m', 'longitudinal_m', 'position_m', 'yaw_deg'):
        s = result[key]
        print(f'{key:16s} ' + ' '.join(f'{s[n]:8.3f}' for n in ('mean', 'rms', 'p95', 'max')))
    best = best_time_offset(reference, candidate, **kw)
    print(f'time offset minimising the position error: {1000 * best:+.0f} ms')
    ok, reasons = verdict(result)
    print('ACCEPTED' if ok else 'NOT ACCEPTED: ' + '; '.join(reasons))
    if not ok and verdict(result, SINGLE_AXIS)[0]:
        print('(inside the single-axis maxima, which did not hold with both errors at once)')
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
