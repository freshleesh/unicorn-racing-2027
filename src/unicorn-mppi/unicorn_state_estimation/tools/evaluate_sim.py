#!/usr/bin/env python3
import argparse
import json
import os

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

from unicorn_vehicle_params import files

LR = files.load_vehicle('SIM').lr


def read(bag, topics):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=bag, storage_id='mcap'),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    reader.set_filter(rosbag2_py.StorageFilter(topics=[t for t in topics if t in types]))
    classes = {t: get_message(types[t]) for t in topics if t in types}
    out = {t: [] for t in topics}
    while reader.has_next():
        topic, raw, received = reader.read_next()
        out[topic].append((received * 1e-9, deserialize_message(raw, classes[topic])))
    return out


def stamp(m):
    return m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec


def ground_truth(messages):
    rows = [(stamp(m), m.x, m.y, m.yaw, m.v_x, m.v_y, m.yaw_rate, m.yaw_accel, m.a_x, m.a_y,
             m.wheel_speed, m.steering_angle, m.slip_ratio_rear) for _, m in messages]
    a = np.array(sorted(rows))
    keys = 't x y yaw vx vy r rdot ax ay wheel steer slip_rear'.split()
    g = {k: a[:, i] for i, k in enumerate(keys)}
    g['yaw'] = np.unwrap(g['yaw'])
    return g


def at(g, t, key):
    return np.interp(t, g['t'], g[key])


def stats(e):
    e = np.abs(np.asarray(e))
    e = e[np.isfinite(e)]
    if not e.size:
        return None
    return {'rmse': float(np.sqrt(np.mean(e ** 2))), 'p95': float(np.percentile(e, 95)),
            'max': float(e.max()), 'n': int(e.size)}


def compare(g, t, vx, vy, r, rdot=None, px=None, py=None, psi=None, min_speed=1.0,
            windows=None):
    inside = (t > g['t'][0]) & (t < g['t'][-1])
    moving = inside & (at(g, t, 'vx') > min_speed)
    if windows:
        mask = np.zeros_like(moving)
        for a, b in windows:
            mask |= (t >= a) & (t <= b)
        moving &= mask
    tm = t[moving]
    beta_true = np.arctan2(at(g, tm, 'vy'), at(g, tm, 'vx'))
    out = {'vy': stats(vy[moving] - at(g, tm, 'vy')),
           'beta': stats(np.arctan2(vy[moving], vx[moving]) - beta_true),
           'r': stats(r[moving] - at(g, tm, 'r')),
           'vx': stats(vx[moving] - at(g, tm, 'vx')),
           'beta_true_p99': float(np.percentile(np.abs(beta_true), 99)),
           'beta_true_max': float(np.abs(beta_true).max()),
           'beta_over_0.15_samples': int((np.abs(beta_true) > 0.15).sum())}
    big = np.abs(beta_true) > 0.15
    if big.sum() > 20:
        out['beta_where_over_0.15'] = stats(
            (np.arctan2(vy[moving], vx[moving]) - beta_true)[big])
    if rdot is not None:
        out['rdot'] = stats(rdot[moving] - at(g, tm, 'rdot'))
    if px is not None:
        cog_x = at(g, tm, 'x') + LR * np.cos(at(g, tm, 'yaw'))
        cog_y = at(g, tm, 'y') + LR * np.sin(at(g, tm, 'yaw'))
        out['position'] = stats(np.hypot(px[moving] - cog_x, py[moving] - cog_y))
        out['yaw'] = stats(np.angle(np.exp(1j * (psi[moving] - at(g, tm, 'yaw')))))
    return out


def load_csv(path):
    return np.genfromtxt(path, delimiter=',', names=True)


def compare_csv(g, c, **kw):
    return compare(g, c['t'], c['vx'], c['vy'], c['r'], c['rdot'], c['px'], c['py'], c['psi'], **kw)


def best_lag(g, t, signal, key, span=0.08):
    shifts = np.arange(-span, span + 1e-9, 0.001)
    moving = at(g, t, 'vx') > 1.0
    errors = [np.mean((signal[moving] - at(g, t[moving] - s, key)) ** 2) for s in shifts]
    return float(shifts[int(np.argmin(errors))])


def live(g, messages, **kw):
    m = [msg for _, msg in messages]
    t = np.array([stamp(x) for x in m])
    r = np.array([x.twist.twist.angular.z for x in m])
    vx = np.array([x.twist.twist.linear.x for x in m])
    vy = np.array([x.twist.twist.linear.y for x in m]) + r * LR     # base_link -> CoG
    q = [x.pose.pose.orientation for x in m]
    psi = np.array([2 * np.arctan2(a.z, a.w) for a in q])
    px = np.array([x.pose.pose.position.x for x in m]) + LR * np.cos(psi)
    py = np.array([x.pose.pose.position.y for x in m]) + LR * np.sin(psi)
    out = compare(g, t, vx, vy, r, None, px, py, psi, **kw)
    out['lag_s'] = {'r': best_lag(g, t, r, 'r'), 'vy': best_lag(g, t, vy, 'vy')}
    return out


def check_imu(g, imu, mount_rpy, lever, bias):
    from scipy.spatial.transform import Rotation
    t = np.array([stamp(m) for _, m in imu])
    f = np.array([(m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z)
                  for _, m in imu]) - np.asarray(bias)
    body = Rotation.from_euler('xyz', mount_rpy).apply(f)
    moving = (at(g, t, 'vx') > 1.0) & (t < g['t'][-1])
    r, rdot = at(g, t, 'r'), at(g, t, 'rdot')
    ex = at(g, t, 'ax') - rdot * lever[1] - r ** 2 * lever[0]
    ey = at(g, t, 'ay') + rdot * lever[0] - r ** 2 * lever[1]
    with_lever = [stats(body[moving, 0] - ex[moving]), stats(body[moving, 1] - ey[moving])]
    without = [stats(body[moving, 0] - at(g, t, 'ax')[moving]),
               stats(body[moving, 1] - at(g, t, 'ay')[moving])]
    return {'with_lever_rmse': [s['rmse'] for s in with_lever],
            'without_lever_rmse': [s['rmse'] for s in without],
            'mean_error': [float(np.mean(body[moving, 0] - ex[moving])),
                           float(np.mean(body[moving, 1] - ey[moving]))]}


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('bag')
    ap.add_argument('--csv', action='append', default=[], help='name=file.csv')
    ap.add_argument('--live', action='store_true')
    ap.add_argument('--check-imu', action='store_true')
    ap.add_argument('--min-speed', type=float, default=1.0)
    ap.add_argument('--json', default='')
    args = ap.parse_args()
    data = read(args.bag, ['/sim/gt_state', '/state_estimator/odom', '/microstrain/imu/data'])
    g = ground_truth(data['/sim/gt_state'])
    result = {}
    for item in args.csv:
        name, path = item.split('=', 1)
        result[name] = compare_csv(g, load_csv(path), min_speed=args.min_speed)
    if args.live and data['/state_estimator/odom']:
        result['live_node'] = live(g, data['/state_estimator/odom'], min_speed=args.min_speed)
    if args.check_imu:
        xyz, rpy = files.mounting('imu_link')
        lever = [xyz[0] - LR, xyz[1]]
        result['sim_imu'] = check_imu(g, data['/microstrain/imu/data'], rpy, lever, [0.0, 0.0, 0.0])
    for name, r in result.items():
        if name == 'sim_imu':
            print('sim IMU vs rigid-body truth: rmse x/y with lever terms '
                  f"{r['with_lever_rmse'][0]:.3f}/{r['with_lever_rmse'][1]:.3f}, without "
                  f"{r['without_lever_rmse'][0]:.3f}/{r['without_lever_rmse'][1]:.3f} m/s^2; "
                  f"mean error {r['mean_error'][0]:+.3f}/{r['mean_error'][1]:+.3f}")
            continue
        line = f'{name:18s}'
        for key in ('beta', 'vy', 'r', 'rdot'):
            s = r.get(key)
            if s:
                line += f" | {key} {s['rmse']:.4f}/{s['p95']:.4f}/{s['max']:.3f}"
        if r.get('position'):
            line += f" | pos {r['position']['rmse']:.3f}"
        line += f" | true |beta| p99 {r['beta_true_p99']:.3f} max {r['beta_true_max']:.3f}"
        if 'lag_s' in r:
            line += f" | lag r {1000 * r['lag_s']['r']:+.0f} ms vy {1000 * r['lag_s']['vy']:+.0f} ms"
        print(line)
    if args.json:
        with open(args.json, 'w') as handle:
            json.dump(result, handle, indent=1)


if __name__ == '__main__':
    main()
