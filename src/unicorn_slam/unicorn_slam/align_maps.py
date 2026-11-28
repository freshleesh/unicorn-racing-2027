"""map (GLIM) -> carto_map (Cartographer) for a map folder, saved as maps/<map>/carto_to_glim.yaml.

Two methods:
  trajectory (preferred): both maps come from the same bag, so the two mapping trajectories are the
      same car path at the same times. Cartographer's trajectory 0 (from /trajectory_query, i.e. the
      running localization node) and GLIM's traj_lidar.txt are turned into base_link poses, matched
      by time (with a GLIM time-offset search) and fitted with a 2D rigid transform.
      carto_tf_bridge does this at startup.
  grid (fallback, CLI):  occupied cells of both 2D grids -> 2D ICP with a coarse rotation search.
      ros2 run unicorn_slam align_maps <map> [--force]
"""
import math
import os
import sys

import numpy as np
import yaml
from PIL import Image
from scipy.spatial import cKDTree


def _cells(stem, occ_thresh):
    meta = yaml.safe_load(open(stem + '.yaml'))
    im = np.array(Image.open(os.path.join(os.path.dirname(stem), meta['image']))).astype(np.float32)
    res, org = meta['resolution'], meta['origin']
    occ = im / 255.0 if meta.get('negate', 0) else (255 - im) / 255.0
    r, c = np.nonzero(occ > occ_thresh)
    h = im.shape[0]
    return np.c_[org[0] + (c + 0.5) * res, org[1] + (h - r - 0.5) * res]


def _rot(t):
    return np.array([[math.cos(t), -math.sin(t)], [math.sin(t), math.cos(t)]])


def _icp(src, tree, dst, R, t, iters, trim):
    for _ in range(iters):
        d, i = tree.query(src @ R.T + t)
        k = d <= np.quantile(d, trim)
        A, B = src[k], dst[i[k]]
        ca, cb = A.mean(0), B.mean(0)
        U, _, Vt = np.linalg.svd((A - ca).T @ (B - cb))
        R = (U @ Vt).T
        if np.linalg.det(R) < 0:
            Vt[1] *= -1
            R = (U @ Vt).T
        t = cb - ca @ R.T
    return R, t


def align(map_dir, name):
    """Return dict(x, y, yaw, precision): p_map = R(yaw) p_carto_map + (x, y)."""
    ref = _cells(os.path.join(map_dir, 'glim', name), 0.5)
    car = _cells(os.path.join(map_dir, name), 0.65)
    tree = cKDTree(ref)
    sub = car[np.random.default_rng(0).choice(len(car), min(3000, len(car)), replace=False)]
    best = None
    for th in np.radians(np.arange(0, 360, 10)):
        R0 = _rot(th)
        R, t = _icp(sub, tree, ref, R0, ref.mean(0) - sub.mean(0) @ R0.T, 25, 0.8)
        sc = np.mean(tree.query(sub @ R.T + t)[0] < 0.15)
        if best is None or sc > best[0]:
            best = (sc, R, t)
    R, t = _icp(car, tree, ref, best[1], best[2], 40, 0.9)
    prec = float(np.mean(tree.query(car @ R.T + t)[0] < 0.10))
    return {'x': float(t[0]), 'y': float(t[1]), 'yaw': float(math.atan2(R[1, 0], R[0, 0])),
            'precision': round(prec, 3)}


def _base2d(Ts):
    return np.array([[M[0, 3], M[1, 3], math.atan2(M[1, 0], M[0, 0])] for M in Ts])


def _rigid2d(A, B):
    ca, cb = A.mean(0), B.mean(0)
    U, _, Vt = np.linalg.svd((A - ca).T @ (B - cb))
    R = (U @ Vt).T
    if np.linalg.det(R) < 0:
        Vt[1] *= -1
        R = (U @ Vt).T
    t = cb - ca @ R.T
    return R, t, np.hypot(*(A @ R.T + t - B).T)


def align_traj(carto_t, carto_T_track, T_track_base, glim_traj_file, T_lidar_base):
    """carto_t [s], carto_T_track: 4x4 tracking-frame poses in carto_map (trajectory 0);
    glim_traj_file: GLIM traj_lidar.txt (t x y z qx qy qz qw, lidar in map).
    Returns dict(x, y, yaw, glim_dt, residual_cm, method='trajectory')."""
    from unicorn_slam.carto_tf_bridge import _mat
    C = _base2d([T @ T_track_base for T in carto_T_track])
    g = np.loadtxt(glim_traj_file)
    G = _base2d([_mat(r[4:8], r[1:4]) @ T_lidar_base for r in g])
    gt = g[:, 0]
    ct = np.asarray(carto_t)
    k = (ct >= gt[0] + 0.5) & (ct <= gt[-1] - 0.5)
    if k.sum() < 50:
        raise RuntimeError(f'only {int(k.sum())} carto nodes overlap the GLIM trajectory in time')
    ct, A = ct[k], C[k, :2]
    best = None
    for dt in np.arange(-0.5, 0.5001, 0.01):   # GLIM stamps vs scan stamps (points_time_offset)
        B = np.c_[np.interp(ct + dt, gt, G[:, 0]), np.interp(ct + dt, gt, G[:, 1])]
        R, t, res = _rigid2d(A, B)
        if best is None or np.median(res) < best[0]:
            best = (float(np.median(res)), dt, R, t, res)
    med, dt, R, t, res = best
    return {'x': float(t[0]), 'y': float(t[1]), 'yaw': float(math.atan2(R[1, 0], R[0, 0])),
            'glim_dt': round(float(dt), 3), 'residual_cm': {'median': round(med * 100, 1),
            'p95': round(float(np.percentile(res, 95)) * 100, 1)}, 'n': int(len(ct)), 'method': 'trajectory'}


def save(map_dir, r):
    with open(os.path.join(map_dir, 'carto_to_glim.yaml'), 'w') as fh:
        fh.write('# static TF map (GLIM) -> carto_map (Cartographer), from align_maps\n')
        yaml.safe_dump(r, fh)


def ensure(map_dir, name, force=False):
    """Load maps/<name>/carto_to_glim.yaml, computing it first if missing (or force)."""
    f = os.path.join(map_dir, 'carto_to_glim.yaml')
    if force or not os.path.isfile(f):
        r = align(map_dir, name)
        r['method'] = 'grid'
        save(map_dir, r)
    return yaml.safe_load(open(f))


def main():
    args = [a for a in sys.argv[1:] if not a.startswith('--')]
    if not args:
        sys.exit(__doc__)
    ws = os.environ.get('UNICORN_WS', os.path.expanduser('~/unicorn_ws'))
    name = args[0]
    d = os.path.join(ws, 'maps', name)
    r = ensure(d, name, force='--force' in sys.argv)
    print(f"{name}: map -> carto_map  x {r['x']:.3f}  y {r['y']:.3f}  yaw {math.degrees(r['yaw']):.2f} deg"
          f"  ({r.get('method', 'grid')})")


if __name__ == '__main__':
    main()
