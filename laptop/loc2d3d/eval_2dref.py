"""Re-evaluate C / E / F against a reference built on the 2D (Cartographer) map, plus
map-independent relative errors.

  REF2D : Mid-360 points (deskewed, levelled with the raw-IMU attitude) in a 5-40 cm band above
          the floor, flattened, matched to the Cartographer 2D map (x, y, yaw).
  RPE   : error of the relative motion over 1 s / 5 s windows against each reference
          (constant map-to-map differences cancel).

  ATT=raw python3 eval_2dref.py
"""
import json
import os

import numpy as np
from scipy.spatial.transform import Rotation as Rot

from attitude import estimate_attitude
from common import (Map2D, exp_se3, from_xyz_rpy, icp, interp_pose, inv, rpy, se3, transform,
                    voxel_down)

D = np.load('data/fast_1109_1937.npz', allow_pickle=True)
I = np.load('data/fast_imu_raw.npz')
tf = dict(zip(D['tf_keys'], D['tf_vals']))
T_b_lidar, R_b_imu = tf['base_link->livox_frame'], tf['base_link->imu_link'][:3, :3]


def su(t, *a):
    t = np.asarray(t); o = np.argsort(t, kind='stable'); t = t[o]; k = np.r_[True, np.diff(t) > 0]
    return (t[k],) + tuple(np.asarray(x)[o][k] for x in a)


odom_t, odom_v = su(D['odom_t'], D['odom_v'])
imu_t, imu_w = su(D['imu_t'], D['imu_w'])
w_base = imu_w @ R_b_imu.T
raw = I['ms_raw']
att_t, att_r, att_p, _ = estimate_attitude(raw[:, 0], raw[:, 4:7] @ R_b_imu.T, raw[:, 1:4] @ R_b_imu.T, odom_t, odom_v)


def twist(t):
    return (np.array([np.interp(t, odom_t, odom_v), 0, 0]),
            np.array([np.interp(t, imu_t, w_base[:, k]) for k in range(3)]))


def delta(t0, t1, step=0.01):
    T = np.eye(4); n = max(1, int(np.ceil(abs(t1 - t0) / step))); dt = (t1 - t0) / n
    for k in range(n):
        v, w = twist(t0 + (k + 0.5) * dt); T = T @ exp_se3(w * dt, v * dt)
    return T


def deskew(P, ts, t_ref):
    v, w = twist(t_ref); dt = (ts - t_ref)[:, None]
    return Rot.from_rotvec(w[None] * dt).apply(P) + v[None] * dt


carto_yaml = os.path.expanduser('~/unicorn_maps/map_1109_1849/map_1109_1849.yaml')
M2 = Map2D(carto_yaml, json.load(open(os.path.join(os.path.dirname(carto_yaml), 'align.json'))))
REF = np.load('out_floor/results.npz')                     # Mid-360 vs GLIM 3D reference
ref_t, ref_T = REF['ref_t'], REF['ref_T']

# ------------------------------------------------------------------ REF2D
flat = lambda T: from_xyz_rpy(T[0, 3], T[1, 3], 0, 0, 0, rpy(T)[2])
r2_t, r2_T, r2_in = [], [], []
T = None
t_prev = None
for k, (P_l, ts) in enumerate(zip(D['lid_pts'], D['lid_ts'])):
    t_ref = float(ts.max())
    P = deskew(transform(T_b_lidar, P_l.astype(np.float64)), ts, t_ref)
    r, p = np.interp(t_ref, att_t, att_r), np.interp(t_ref, att_t, att_p)
    P = transform(from_xyz_rpy(0, 0, 0, r, p, 0), P)          # level
    P = P[(P[:, 2] > 0.05) & (P[:, 2] < 0.40)]               # wall band above the floor
    P[:, 2] = 0.0
    P = voxel_down(P, 0.05)
    T = flat(ref_T[0]) if T is None else flat(T @ delta(t_prev, t_ref))
    T, info = icp(M2, P, T, '3dof', max_dist=0.5, iters=20, kernel=0.1, post=flat)
    r2_t.append(t_ref); r2_T.append(T); r2_in.append(info['inlier']); t_prev = t_ref
r2_t, r2_T = np.array(r2_t), np.array(r2_T)
print(f'REF2D: {len(r2_t)} frames, inlier median {np.median(r2_in):.2f}')
d = np.array([np.r_[(T2[:2, 3] - interp_pose(t, ref_t, ref_T)[:2, 3]) * 100,
                    np.degrees(rpy(se3(interp_pose(t, ref_t, ref_T)[:3, :3].T @ T2[:3, :3]))[2])]
              for t, T2 in zip(r2_t, r2_T)])
print(f'REF2D vs REF3D (the two references): offset ({d[:, 0].mean():+.1f}, {d[:, 1].mean():+.1f}) cm, '
      f'horizontal RMS {np.sqrt(np.mean(np.sum(d[:, :2] ** 2, 1))):.1f} cm, '
      f'after offset {np.sqrt(np.mean(np.sum((d[:, :2] - d[:, :2].mean(0)) ** 2, 1))):.1f} cm, yaw RMS {np.sqrt(np.mean(d[:, 2] ** 2)):.2f} deg')
np.savez('out_2dref.npz', r2_t=r2_t, r2_T=r2_T)

# ------------------------------------------------------------------ evaluation
runs = [('C: 3D map + IMU + floor', np.load('out_floor/results.npz'), 'C'),
        ('F: 2D map (3D slice) + IMU', np.load('out_2dslice/results.npz'), 'F'),
        ('E: 2D map (Carto) + IMU', np.load('out_2d/results.npz'), 'E')]


def abs_err(ts, Ts, rt, rT):
    e = []
    for t, T in zip(ts, Ts):
        if rt[0] <= t <= rt[-1]:
            R = interp_pose(t, rt, rT)
            e.append([*(T[:2, 3] - R[:2, 3]) * 100, np.degrees(rpy(se3(R[:3, :3].T @ T[:3, :3]))[2])])
    e = np.array(e)
    h = np.hypot(e[:, 0], e[:, 1])
    return np.sqrt(np.mean(h ** 2)), np.percentile(h, 95), np.sqrt(np.mean(e[:, 2] ** 2))


def rpe(ts, Ts, rt, rT, dt):
    """relative-motion error over windows of dt seconds (2D: translation cm, yaw deg)."""
    et, ey = [], []
    for i, t in enumerate(ts):
        j = np.searchsorted(ts, t + dt)
        if j >= len(ts) or ts[j] > rt[-1] or t < rt[0]:
            continue
        A = flat(Ts[i]); B = flat(Ts[j])
        Ra = flat(interp_pose(t, rt, rT)); Rb = flat(interp_pose(ts[j], rt, rT))
        dE = inv(inv(Ra) @ Rb) @ (inv(A) @ B)
        et.append(np.hypot(dE[0, 3], dE[1, 3]) * 100); ey.append(abs(np.degrees(rpy(dE)[2])))
    et, ey = np.array(et), np.array(ey)
    return np.sqrt(np.mean(et ** 2)), np.sqrt(np.mean(ey ** 2))


print('\n절대 오차 (수평 RMS cm / 상위5% cm / yaw RMS deg)')
print(f"{'':30s} {'기준 = 3D 맵 (Mid-360)':>26s}   {'기준 = 2D 맵 (Mid-360 단면)':>28s}")
for name, R, k in runs:
    a = abs_err(R[f'{k}_t'], R[f'{k}_T'], ref_t, ref_T)
    b = abs_err(R[f'{k}_t'], R[f'{k}_T'], r2_t, r2_T)
    print(f'{name:30s} {a[0]:8.1f} {a[1]:7.1f} {a[2]:7.2f}      {b[0]:8.1f} {b[1]:7.1f} {b[2]:7.2f}')
print('\n상대 오차 RPE (1 s 창 / 5 s 창: 이동량 RMS cm, yaw RMS deg) - 맵 차이 상쇄')
print(f"{'':30s} {'기준 3D':>28s}   {'기준 2D':>28s}")
for name, R, k in runs:
    out = []
    for rt, rT in ((ref_t, ref_T), (r2_t, r2_T)):
        for dt in (1.0, 5.0):
            out += list(rpe(R[f'{k}_t'], R[f'{k}_T'], rt, rT, dt))
    print(f'{name:30s} ' + '  '.join(f'{out[i]:5.1f}/{out[i + 1]:4.2f}' for i in (0, 2)) + '     '
          + '  '.join(f'{out[i]:5.1f}/{out[i + 1]:4.2f}' for i in (4, 6)))
