"""2D scan (GL-5) -> 3D map (GLIM) localization vs a Mid-360 6DoF reference.

  python3 run_experiment.py data/fast_1109_1937.npz <map.pcd> out/

Trackers (all estimate T_map_base, predicted between frames with wheel speed + MicroStrain gyro):
  REF : Mid-360 3D scan -> map, point-to-plane ICP, 6 DoF (well constrained: floor + walls)
  A   : GL-5 2D scan -> map, 6 DoF free (no IMU attitude)          -> observability check
  B   : GL-5 2D scan -> map, roll/pitch from MicroStrain, ICP on yaw, x, y, z (no floor info)
Per frame the ICP Hessian H gives the information per DoF; with a range noise sigma_r the
expected std of DoF k (others free) is sigma_r * sqrt((H^-1)_kk).
"""
import json
import os
import sys
import time

import numpy as np
from scipy.spatial.transform import Rotation as Rot, Slerp

from common import (FloorModel, Map2D, Map2DFromSlice, MapModel, exp_se3, from_xyz_rpy, icp, interp_pose, inv, rpy, se3, transform,
                    voxel_down)

SIGMA_R = 0.02   # assumed per-point range noise [m] for the predicted std

data_path, map_path, out_dir = sys.argv[1], sys.argv[2], sys.argv[3]
os.makedirs(out_dir, exist_ok=True)
D = np.load(data_path, allow_pickle=True)
tf = dict(zip(D['tf_keys'], D['tf_vals']))
T_b_lidar = tf['base_link->livox_frame']
T_b_laser = tf['base_link->gl5_laser']
T_b_imu = tf['base_link->imu_link']
R_b_imu = T_b_imu[:3, :3]

def sorted_unique(t, *arrays):
    t = np.asarray(t)
    o = np.argsort(t, kind='stable')
    t = t[o]
    keep = np.concatenate([[True], np.diff(t) > 0])
    return (t[keep],) + tuple(np.asarray(a)[o][keep] for a in arrays)


odom_t, odom_v = sorted_unique(D['odom_t'], D['odom_v'])
imu_t, imu_w, imu_q = sorted_unique(D['imu_t'], D['imu_w'], D['imu_q'])
print(f'imu {len(imu_t)} samples after sort/dedupe ({len(D["imu_t"]) - len(imu_t)} dropped)')
w_base = imu_w @ R_b_imu.T                      # gyro in base frame
imu_slerp = Slerp(imu_t, Rot.from_quat(imu_q))


def twist(t):
    v = np.interp(t, odom_t, odom_v)
    w = np.array([np.interp(t, imu_t, w_base[:, k]) for k in range(3)])
    return np.array([v, 0.0, 0.0]), w


def delta(t0, t1, step=0.01):
    """Body motion from t0 to t1 (T_b0_b1) by integrating wheel speed + gyro."""
    T = np.eye(4)
    n = max(1, int(np.ceil(abs(t1 - t0) / step)))
    dt = (t1 - t0) / n
    for k in range(n):
        v, w = twist(t0 + (k + 0.5) * dt)
        T = T @ exp_se3(w * dt, v * dt)
    return T


def deskew(P_b, ts, t_ref):
    """Points measured at times ts (body frame at that time) -> body frame at t_ref
    (constant twist over the frame)."""
    v, w = twist(t_ref)
    dt = (ts - t_ref)[:, None]
    R = Rot.from_rotvec(w[None, :] * dt)
    return R.apply(P_b) + v[None, :] * dt


ATT = os.environ.get('ATT', 'filter')        # 'filter' = MicroStrain EKF output, 'raw' = attitude.py
if ATT == 'raw':
    from attitude import estimate_attitude
    _raw = np.load(os.path.join(os.path.dirname(data_path), 'fast_imu_raw.npz'))['ms_raw']
    att_t, att_r, att_p, _ = estimate_attitude(_raw[:, 0], _raw[:, 4:7] @ R_b_imu.T, _raw[:, 1:4] @ R_b_imu.T,
                                               odom_t, odom_v)
    print(f'attitude: raw IMU (gyro + accel, wheel-speed aided, no magnetometer)')


def imu_roll_pitch(t):
    """Roll, pitch of base_link w.r.t. gravity (yaw ignored)."""
    if ATT == 'raw':
        return np.array([np.interp(t, att_t, att_r), np.interp(t, att_t, att_p)])
    R_w_imu = imu_slerp(np.clip(t, imu_t[0], imu_t[-1])).as_matrix()
    R_w_b = R_w_imu @ R_b_imu.T
    return rpy(se3(R_w_b))[:2]


def pred_std(H, idx):
    Hs = H[np.ix_(idx, idx)]
    try:
        C = np.linalg.inv(Hs + 1e-12 * np.eye(len(idx)))
        return SIGMA_R * np.sqrt(np.clip(np.diag(C), 0, None))
    except np.linalg.LinAlgError:
        return np.full(len(idx), np.inf)


t_start = time.time()
M = MapModel(map_path)
FL = FloorModel(M)
CARTO = os.environ.get('CARTO', os.path.expanduser('~/unicorn_maps/map_1109_1849/map_1109_1849.yaml'))
M2 = None
if 'E' in os.environ.get('RUNS', 'A,B'):
    M2 = Map2D(CARTO, json.load(open(os.path.join(os.path.dirname(CARTO), 'align.json'))))
    print(f'2D map (Cartographer, in the GLIM frame): {len(M2.P)} occupied cells')
M2S = None
if 'F' in os.environ.get('RUNS', 'A,B'):
    M2S = Map2DFromSlice(M, FL)
    print(f'2D map (slice of the GLIM 3D map at 9-19 cm above floor): {len(M2S.P)} cells')
print(f'map {len(M.P)} pts, floor grid measured {FL.coverage * 100:.0f}% ({time.time() - t_start:.1f} s)')

# ------------------------------------------------------------------ REF (Mid-360, 6 DoF)
lid_t = D['lid_t']
ref_t, ref_T, ref_info = [], [], []
init_path = os.path.join(os.path.dirname(data_path), 'init_T.npy')
# start pose from the global search (global_init on the standstill at the bag start)
T = np.load(init_path) if os.path.exists(init_path) else inv(T_b_lidar)
t_prev = None
for k, (t_hdr, P_l, ts) in enumerate(zip(lid_t, D['lid_pts'], D['lid_ts'])):
    t_ref = float(ts.max()) if len(ts) else t_hdr
    P_b = transform(T_b_lidar, P_l.astype(np.float64))
    P_b = deskew(P_b, ts, t_ref)
    P_b = voxel_down(P_b, 0.2)
    if t_prev is not None:
        T = T @ delta(t_prev, t_ref)
    first = k == 0
    T, info = icp(M, P_b, T, '6dof', max_dist=2.0 if first else 0.8, iters=40 if first else 20, kernel=0.1)
    if first:
        print(f'REF init: inlier {info["inlier"]:.2f}, rmse {info["rmse"]:.3f} m, pose {np.round(T[:3, 3], 2)} '
              f'rpy(deg) {np.round(np.degrees(rpy(T)), 1)}')
    ref_t.append(t_ref); ref_T.append(T.copy()); ref_info.append((info['inlier'], info['rmse']))
    if k % 200 == 0:
        print(f'  REF frame {k}/{len(lid_t)}  inlier {info["inlier"]:.2f}  ({time.time() - t_start:.0f} s)', flush=True)
    t_prev = t_ref
ref_t = np.array(ref_t)
ref_T = np.array(ref_T)
ref_info = np.array(ref_info)
print(f'REF: {len(ref_t)} frames, inlier median {np.median(ref_info[:, 0]):.2f}, rmse median '
      f'{np.median(ref_info[:, 1]) * 100:.1f} cm ({time.time() - t_start:.0f} s)')


# ------------------------------------------------------------------ A / B (GL-5 2D scan)
def attitude_post(name):
    """How z / roll / pitch are set for each variant (None = estimated by ICP or held)."""
    if name == 'C':                                         # IMU roll/pitch + floor height
        def post(T, t):
            r, p = imu_roll_pitch(t)
            y = rpy(T)[2]
            return from_xyz_rpy(T[0, 3], T[1, 3], FL.height(T[0, 3], T[1, 3]), r, p, y)
        return post
    if name in ('E', 'F'):                                  # 2D localization: x, y, yaw only
        def post(T, t):
            return from_xyz_rpy(T[0, 3], T[1, 3], 0.0, 0.0, 0.0, rpy(T)[2])
        return post
    if name == 'D':                                         # floor height + floor slope
        def post(T, t):
            y = rpy(T)[2]
            r, p = FL.roll_pitch(T[0, 3], T[1, 3], y)
            return from_xyz_rpy(T[0, 3], T[1, 3], FL.height(T[0, 3], T[1, 3]), r, p, y)
        return post
    return None


def run_2d(mode, name=''):
    post_t = attitude_post(name)
    out_t, out_T, out_std, out_info = [], [], [], []
    scan_t = D['scan_t']
    t0 = scan_t[0]
    k0 = int(np.searchsorted(scan_t, ref_t[0]))            # start once the reference exists
    T = None
    t_prev = None
    STRIDE = 4                                              # 40 Hz scans -> 10 Hz (like the Mid-360)
    for n_done, k in enumerate(range(k0, len(scan_t), STRIDE)):
        if n_done % 100 == 0:
            print(f'  {mode}: scan {n_done}/{(len(scan_t) - k0) // STRIDE}', flush=True)
        P_s, tb = D['scan_pts'][k].astype(np.float64), D['scan_beam_t'][k]
        if len(P_s) < 50:
            continue
        t_ref = float(tb.max())
        P_b = deskew(transform(T_b_laser, P_s), tb, t_ref)
        if name in ('E', 'F'):                              # tilt-compensate, then flatten to 2D
            r_, p_ = imu_roll_pitch(t_ref)
            P_b = transform(from_xyz_rpy(0, 0, 0, r_, p_, 0), P_b)
            P_b[:, 2] = 0.0
        if T is None:
            T = interp_pose(t_ref, ref_t, ref_T)            # same start as the reference
        else:
            T = T @ delta(t_prev, t_ref)
        if mode == '4dof':                                  # attitude from the IMU
            r, p = imu_roll_pitch(t_ref)
            y = rpy(T)[2]
            T = from_xyz_rpy(*T[:3, 3], r, p, y)
        post = None
        if post_t is not None:
            post = (lambda tr: (lambda T_: post_t(T_, tr)))(t_ref)
            T = post(T)
        T, info = icp({'E': M2, 'F': M2S}.get(name, M), P_b, T, mode, max_dist=0.5, iters=15, kernel=0.1, post=post)
        idx = {'6dof': [0, 1, 2, 3, 4, 5], '4dof': [2, 3, 4, 5], '3dof': [2, 3, 4]}[mode]
        out_t.append(t_ref); out_T.append(T.copy()); out_std.append(pred_std(info['H'], idx))
        out_info.append((info['inlier'], info['rmse']))
        t_prev = t_ref
    return np.array(out_t), np.array(out_T), np.array(out_std), np.array(out_info)


res = {}
RUNS = os.environ.get('RUNS', 'A,B').split(',')
for name, mode in [(n, m) for n, m in (('A', '6dof'), ('B', '4dof'), ('C', '3dof'), ('D', '3dof'), ('E', '3dof'), ('F', '3dof'))
                   if n in RUNS]:
    t1 = time.time()
    res[name] = run_2d(mode, name)
    print(f'{name} ({mode}): {len(res[name][0])} scans in {time.time() - t1:.0f} s')


# ------------------------------------------------------------------ errors vs REF
def errors(ts, Ts):
    e = []
    for t, T in zip(ts, Ts):
        if t < ref_t[0] or t > ref_t[-1]:
            e.append([np.nan] * 6)
            continue
        R = interp_pose(t, ref_t, ref_T)
        dp = T[:3, 3] - R[:3, 3]
        dr = rpy(se3(R[:3, :3].T @ T[:3, :3]))
        e.append([*dp, *dr])
    return np.array(e)


summary = {}
np.savez(os.path.join(out_dir, 'results.npz'), ref_t=ref_t, ref_T=ref_T, ref_info=ref_info,
         **{f'{n}_{k}': v for n, r in res.items() for k, v in zip(('t', 'T', 'std', 'info'), r)},
         **{f'{n}_err': errors(r[0], r[1]) for n, r in res.items()})
for name, (ts, Ts, std, info) in res.items():
    e = errors(ts, Ts)
    ok = np.isfinite(e).all(1)
    labels = ['x', 'y', 'z', 'roll', 'pitch', 'yaw']
    s = {}
    for i, lab in enumerate(labels):
        v = np.abs(e[ok, i]) * (180 / np.pi if i >= 3 else 100)
        s[lab] = {'rmse': float(np.sqrt(np.mean(v ** 2))), 'p95': float(np.percentile(v, 95)),
                  'max': float(v.max()), 'unit': 'deg' if i >= 3 else 'cm'}
    # Hessian order is [rx, ry, rz, tx, ty, tz] -> A: roll, pitch, yaw, x, y, z ; B: yaw, x, y, z
    std_labels = {'A': ['roll', 'pitch', 'yaw', 'x', 'y', 'z'], 'B': ['yaw', 'x', 'y', 'z']}.get(name, ['yaw', 'x', 'y'])
    med_std = np.nanmedian(np.where(np.isfinite(std), std, np.nan), axis=0)
    s['predicted_std_median'] = {lab: float(v * (180 / np.pi if lab in ('roll', 'pitch', 'yaw') else 100))
                                 for lab, v in zip(std_labels, med_std)}
    s['inlier_median'] = float(np.median(info[:, 0]))
    summary[name] = s
with open(os.path.join(out_dir, 'summary.json'), 'w') as f:
    json.dump(summary, f, indent=1)
print(json.dumps(summary, indent=1))
print(f'total {time.time() - t_start:.0f} s')
