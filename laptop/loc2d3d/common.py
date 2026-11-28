"""2D scan -> 3D map localization experiment: shared math, map and bag helpers.

Poses are 4x4 homogeneous matrices, T_a_b maps points from frame b to frame a.
"""
import os
import struct

import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation as Rot


# ----------------------------------------------------------------------------- SE3
def se3(R=np.eye(3), t=np.zeros(3)):
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = t
    return T


def inv(T):
    Ti = np.eye(4)
    Ti[:3, :3] = T[:3, :3].T
    Ti[:3, 3] = -T[:3, :3].T @ T[:3, 3]
    return Ti


def transform(T, P):
    return P @ T[:3, :3].T + T[:3, 3]


def exp_se3(w, v):
    """Left-perturbation increment: rotation vector w, translation v (small)."""
    return se3(Rot.from_rotvec(w).as_matrix(), v)


def rpy(T):
    """roll, pitch, yaw (ZYX, radians)."""
    y, p, r = Rot.from_matrix(T[:3, :3]).as_euler('ZYX')
    return np.array([r, p, y])


def from_xyz_rpy(x, y, z, roll, pitch, yaw):
    return se3(Rot.from_euler('ZYX', [yaw, pitch, roll]).as_matrix(), np.array([x, y, z]))


def tf_msg_to_T(tr):
    q = tr.rotation
    return se3(Rot.from_quat([q.x, q.y, q.z, q.w]).as_matrix(),
               np.array([tr.translation.x, tr.translation.y, tr.translation.z]))


def interp_pose(t, times, poses):
    """Linear translation + slerp rotation, times sorted."""
    i = np.searchsorted(times, t)
    if i <= 0:
        return poses[0]
    if i >= len(times):
        return poses[-1]
    a, b = times[i - 1], times[i]
    w = (t - a) / max(1e-9, b - a)
    Ta, Tb = poses[i - 1], poses[i]
    dR = Rot.from_matrix(Ta[:3, :3].T @ Tb[:3, :3]).as_rotvec()
    R = Ta[:3, :3] @ Rot.from_rotvec(w * dR).as_matrix()
    return se3(R, (1 - w) * Ta[:3, 3] + w * Tb[:3, 3])


# ----------------------------------------------------------------------------- map
def load_pcd_xyz(path):
    with open(path, 'rb') as f:
        header = {}
        while True:
            line = f.readline().decode('ascii', 'replace').strip()
            k, _, v = line.partition(' ')
            header[k] = v
            if k == 'DATA':
                break
        fields = header['FIELDS'].split()
        sizes = [int(s) for s in header['SIZE'].split()]
        n = int(header['POINTS'])
        assert header['DATA'] == 'binary', 'only binary PCD'
        step = sum(sizes)
        raw = np.frombuffer(f.read(n * step), dtype=np.uint8).reshape(n, step)
    out = []
    off = 0
    for name, sz in zip(fields, sizes):
        if name in ('x', 'y', 'z'):
            out.append(raw[:, off:off + 4].copy().view(np.float32).ravel())
        off += sz
    return np.stack(out, 1).astype(np.float64)


def voxel_down(P, v):
    keys = np.floor(P / v).astype(np.int64)
    _, idx = np.unique(keys, axis=0, return_index=True)
    return P[np.sort(idx)]


class MapModel:
    """Map points + PCA normals + planarity, with a KD-tree for correspondences."""

    def __init__(self, pcd_path, voxel=0.05, k=16):
        P = voxel_down(load_pcd_xyz(pcd_path), voxel)
        tree = cKDTree(P)
        _, nn = tree.query(P, k=k)
        nb = P[nn]                                      # (N, k, 3)
        c = nb - nb.mean(1, keepdims=True)
        C = np.einsum('nki,nkj->nij', c, c) / k
        ev, evec = np.linalg.eigh(C)                    # ascending
        self.P = P
        self.N = evec[:, :, 0]                          # smallest-eigenvalue direction
        self.planarity = 1.0 - ev[:, 0] / np.maximum(ev.sum(1), 1e-12) * 3.0   # 1 = perfect plane
        self.tree = tree

    def floor_normal(self):
        """Dominant floor plane normal (for reporting map tilt, not used in localization)."""
        z = self.P[:, 2]
        hist, edges = np.histogram(z, bins=200)
        zf = edges[np.argmax(hist)]
        sel = (np.abs(z - zf) < 0.05) & (np.abs(self.N[:, 2]) > 0.9) & (self.planarity > 0.9)
        n = self.N[sel] * np.sign(self.N[sel, 2:3])
        n = n.mean(0)
        return n / np.linalg.norm(n), zf, int(sel.sum())


# ----------------------------------------------------------------------------- ICP
def icp(map_model, P_body, T_init, mode='6dof', max_dist=0.5, iters=20, kernel=0.1,
        ridge=1e-6, min_planarity=0.5, post=None):
    """Point-to-plane Gauss-Newton with a Geman-McClure kernel.

    P_body: points in the body frame; T_init: map<-body.
    mode '6dof' : estimate all 6 DoF.
         '4dof' : roll/pitch held (yaw about map z + x, y, z estimated).
         '3dof' : yaw, x, y estimated; z / roll / pitch set by post(T) after every step.
    Returns T, info dict (Hessian of the last iteration in [rx, ry, rz, tx, ty, tz] order,
    inlier ratio, rmse).
    """
    T = T_init.copy()
    H = np.zeros((6, 6))
    dist = max_dist
    info = {}
    for it in range(iters):
        Q = transform(T, P_body)
        d, j = map_model.tree.query(Q, distance_upper_bound=dist)
        ok = np.isfinite(d)
        ok[ok] &= map_model.planarity[j[ok]] >= min_planarity
        if ok.sum() < 20:
            info.update(ok=False, inlier=ok.mean(), H=H, rmse=np.nan, n=int(ok.sum()))
            return T, info
        q = Q[ok]
        n = map_model.N[j[ok]]
        r = np.einsum('ij,ij->i', n, q - map_model.P[j[ok]])
        J = np.hstack([np.cross(q, n), n])             # d r / d [w, v] (left perturbation)
        w = (kernel ** 2) / (kernel ** 2 + r ** 2) ** 2  # Geman-McClure weights
        H = (J * w[:, None]).T @ J
        g = (J * w[:, None]).T @ r
        if mode == '6dof':
            dx = -np.linalg.solve(H + ridge * np.eye(6), g)
        else:                                          # rz, tx, ty (, tz) only
            idx = [2, 3, 4, 5] if mode == '4dof' else [2, 3, 4]
            Hs = H[np.ix_(idx, idx)]
            dxs = -np.linalg.solve(Hs + ridge * np.eye(len(idx)), g[idx])
            dx = np.zeros(6)
            dx[idx] = dxs
        # clamp the step (robustness against degenerate directions)
        dx[:3] = np.clip(dx[:3], -0.05, 0.05)
        dx[3:] = np.clip(dx[3:], -0.3, 0.3)
        T = exp_se3(dx[:3], dx[3:]) @ T
        if post is not None:
            T = post(T)
        if it >= 2:
            dist = max(0.15, 0.7 * dist)
        if np.linalg.norm(dx[:3]) < 1e-4 and np.linalg.norm(dx[3:]) < 1e-3:
            break
    info.update(ok=True, inlier=float(ok.mean()), H=H, rmse=float(np.sqrt(np.mean(r ** 2))), n=int(ok.sum()))
    return T, info


# ----------------------------------------------------------------------------- bag
def read_bag(path, topics):
    """Yield (topic, t_receive_ns, msg) for the given topics, in bag order."""
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=path, storage_id='mcap'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    cls = {t: get_message(types[t]) for t in topics if t in types}
    r.set_filter(rosbag2_py.StorageFilter(topics=list(cls)))
    while r.has_next():
        topic, data, t = r.read_next()
        yield topic, t, deserialize_message(data, cls[topic])


def stamp(msg):
    return msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec


def livox_points(msg):
    """x, y, z (float32) and absolute timestamp (float64 ns -> s) per point."""
    n = msg.width * msg.height
    raw = np.frombuffer(msg.data, dtype=np.uint8).reshape(n, msg.point_step)
    xyz = raw[:, 0:12].copy().view(np.float32).reshape(n, 3).astype(np.float64)
    ts = raw[:, 18:26].copy().view(np.float64).ravel() * 1e-9
    return xyz, ts


def scan_points(msg):
    """GL-5 LaserScan -> points in the laser frame (z = 0) and per-beam time."""
    rng = np.asarray(msg.ranges, dtype=np.float64)
    n = rng.size
    ang = msg.angle_min + np.arange(n) * msg.angle_increment
    ok = np.isfinite(rng) & (rng > max(0.15, msg.range_min)) & (rng < msg.range_max)
    t = stamp(msg) + np.arange(n) * msg.time_increment
    P = np.stack([rng * np.cos(ang), rng * np.sin(ang), np.zeros(n)], 1)
    return P[ok], t[ok]


def global_init(map_model, P_body, z_guess, grid=1.0, yaw_step_deg=10, thr=0.25, top=8, log=print):
    """Brute-force (x, y, yaw) search over the map extent, then ICP refinement of the best few.
    P_body: dense body-frame cloud of a standstill; z_guess: body height in the map frame."""
    S = voxel_down(P_body, 0.4)
    lo, hi = map_model.P[:, :2].min(0), map_model.P[:, :2].max(0)
    xs = np.arange(lo[0], hi[0], grid)
    ys = np.arange(lo[1], hi[1], grid)
    yaws = np.radians(np.arange(0, 360, yaw_step_deg))
    best = []
    for yaw in yaws:
        Rz = Rot.from_euler('z', yaw).as_matrix()
        Q0 = S @ Rz.T
        for x in xs:
            Q = Q0 + np.array([x, 0.0, z_guess])
            for y in ys:
                d, _ = map_model.tree.query(Q + np.array([0.0, y, 0.0]), distance_upper_bound=thr)
                best.append((np.isfinite(d).mean(), x, y, yaw))
    best.sort(reverse=True)
    log(f'global search: {len(best)} poses, best coarse scores {[round(b[0], 2) for b in best[:top]]}')
    results = []
    for score, x, y, yaw in best[:top]:
        T0 = from_xyz_rpy(x, y, z_guess, 0, 0, yaw)
        T, info = icp(map_model, voxel_down(P_body, 0.15), T0, '6dof', max_dist=1.5, iters=50, kernel=0.15)
        d, _ = map_model.tree.query(transform(T, voxel_down(P_body, 0.15)), distance_upper_bound=0.1)
        results.append((np.isfinite(d).mean(), T))
        log(f'  refine from ({x:.1f}, {y:.1f}, {np.degrees(yaw):.0f} deg): fit(<10 cm) {results[-1][0]:.2f} '
            f'-> ({T[0, 3]:.2f}, {T[1, 3]:.2f}, {T[2, 3]:.2f}) yaw {np.degrees(rpy(T)[2]):.1f}')
    results.sort(key=lambda r: -r[0])
    return results[0][1], results[0][0]


class FloorModel:
    """Floor height and normal on a 2D grid, from the map's near-horizontal planar points.
    Per cell the LOWEST horizontal surface is taken (tables/boxes above it are ignored);
    empty cells take the nearest filled cell."""

    def __init__(self, map_model, cell=0.25, min_pts=3):
        P, N, pl = map_model.P, map_model.N, map_model.planarity
        sel = (np.abs(N[:, 2]) > 0.95) & (pl > 0.8)
        P = P[sel]
        z_dom = map_model.floor_normal()[1]
        P = P[np.abs(P[:, 2] - z_dom) < 0.5]                # floor band (slopes allowed)
        self.cell = cell
        self.origin = P[:, :2].min(0) - cell
        ij = np.floor((P[:, :2] - self.origin) / cell).astype(int)
        shape = tuple(int(x) for x in ij.max(0) + 2)
        key = ij[:, 0] * shape[1] + ij[:, 1]
        order = np.lexsort((P[:, 2], key))
        key, Pz = key[order], P[order]
        H = np.full(shape[0] * shape[1], np.nan)
        starts = np.r_[0, np.flatnonzero(np.diff(key)) + 1]
        ends = np.r_[starts[1:], len(key)]
        for s, e in zip(starts, ends):
            if e - s < min_pts:
                continue
            z = Pz[s:e, 2]
            low = z[z < z[0] + 0.05]                        # lowest surface in the cell
            H[key[s]] = np.median(low)
        H = H.reshape(shape)
        meas = np.isfinite(H)
        # 3x3 nan-median over measured cells: removes single-cell spikes (wrong lowest surface)
        Hp = np.pad(H, 1, constant_values=np.nan)
        stack = np.stack([Hp[1 + a:Hp.shape[0] - 1 + a, 1 + b:Hp.shape[1] - 1 + b]
                          for a in (-1, 0, 1) for b in (-1, 0, 1)], -1)
        with np.errstate(all='ignore'):
            Hm = np.nanmedian(stack, -1)
        H = np.where(meas, Hm, np.nan)
        # normals: plane fit to measured heights in a 5x5 neighbourhood (level if too few / bad fit)
        Nrm = np.zeros(shape + (3,))
        Nrm[..., 2] = 1.0
        r = 2
        for i, j in np.argwhere(meas):
            a0, a1, b0, b1 = max(0, i - r), i + r + 1, max(0, j - r), j + r + 1
            blk = H[a0:a1, b0:b1]
            ok = np.isfinite(blk)
            if ok.sum() < 8:
                continue
            ii, jj = np.nonzero(ok)
            A = np.c_[ii * cell, jj * cell, np.ones(len(ii))]
            coef, res, *_ = np.linalg.lstsq(A, blk[ok], rcond=None)
            if len(res) and np.sqrt(res[0] / len(ii)) > 0.03:   # not a plane (edges, clutter)
                continue
            n = np.array([-coef[0], -coef[1], 1.0])
            Nrm[i, j] = n / np.linalg.norm(n)
        self.coverage = meas.mean()
        idx = np.argwhere(meas)
        _, nn = cKDTree(idx).query(np.argwhere(~meas))
        fill = tuple(idx[nn].T)
        H[~meas] = H[fill]
        Nrm[~meas] = Nrm[fill]
        self.H, self.Nrm = H, Nrm

    def _ij(self, x, y):
        i = int(np.clip((x - self.origin[0]) / self.cell, 0, self.H.shape[0] - 1))
        j = int(np.clip((y - self.origin[1]) / self.cell, 0, self.H.shape[1] - 1))
        return i, j

    def height(self, x, y):
        return float(self.H[self._ij(x, y)])

    def normal(self, x, y):
        return self.Nrm[self._ij(x, y)]

    def roll_pitch(self, x, y, yaw):
        """Roll/pitch (ZYX) of a body resting on the floor at heading yaw: body z = floor normal."""
        n = self.normal(x, y)
        fwd = np.array([np.cos(yaw), np.sin(yaw), 0.0])
        bx = fwd - n * (fwd @ n)
        bx /= np.linalg.norm(bx)
        by = np.cross(n, bx)
        Rb = np.stack([bx, by, n], 1)
        _, p, r = Rot.from_matrix(Rb).as_euler('ZYX')
        return r, p


class Map2D:
    """Occupancy-grid map (map_server pgm/yaml) as 2D points (z = 0) with line normals, in the
    GLIM map frame. align = dict(yaw_deg, tx, ty) with p_grid = R(yaw) p_glim + t."""

    def __init__(self, yaml_path, align=None, occ_max=89, k=8):
        import yaml as _yaml
        meta = _yaml.safe_load(open(yaml_path))
        img_path = meta['image'] if os.path.isabs(meta['image']) else os.path.join(os.path.dirname(yaml_path), meta['image'])
        with open(img_path, 'rb') as f:
            magic = f.readline().strip()
            line = f.readline()
            while line.startswith(b'#'):
                line = f.readline()
            w, h = map(int, line.split())
            maxv = int(f.readline())
            img = np.frombuffer(f.read(w * h), dtype=np.uint8).reshape(h, w)
        assert magic == b'P5' and maxv == 255
        res = float(meta['resolution'])
        ox, oy = meta['origin'][:2]
        rows, cols = np.nonzero(img < occ_max)
        xy = np.c_[ox + (cols + 0.5) * res, oy + (h - 1 - rows + 0.5) * res]      # image row 0 = top
        if align is not None:                                                     # grid -> GLIM
            a = np.radians(align['yaw_deg'])
            Rm = np.array([[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]])
            xy = (xy - np.array([align['tx'], align['ty']])) @ Rm                  # R^T (p - t)
        P = np.c_[xy, np.zeros(len(xy))]
        tree = cKDTree(P)
        _, nn = tree.query(P, k=k)
        nb = xy[nn]
        c = nb - nb.mean(1, keepdims=True)
        C = np.einsum('nki,nkj->nij', c, c) / k
        ev, evec = np.linalg.eigh(C)
        self.P = P
        self.N = np.c_[evec[:, :, 0], np.zeros(len(xy))]                          # in-plane normal
        self.planarity = 1.0 - ev[:, 0] / np.maximum(ev.sum(1), 1e-12) * 2.0
        self.tree = tree


class Map2DFromSlice(Map2D):
    """2D map = horizontal slice of the 3D map at the 2D LiDAR height (same map source as the
    3D variants -> isolates 2D-vs-3D matching from map-to-map differences)."""

    def __init__(self, map_model, floor_model, z_lo=0.09, z_hi=0.19, res=0.05, k=8):
        P = map_model.P
        zf = np.array([floor_model.height(x, y) for x, y in P[:, :2]])
        band = (P[:, 2] - zf > z_lo) & (P[:, 2] - zf < z_hi) & (np.abs(map_model.N[:, 2]) < 0.5)
        xy = np.unique(np.floor(P[band, :2] / res).astype(np.int64), axis=0) * res + res / 2
        P2 = np.c_[xy, np.zeros(len(xy))]
        tree = cKDTree(P2)
        _, nn = tree.query(P2, k=k)
        nb = xy[nn]
        c = nb - nb.mean(1, keepdims=True)
        C = np.einsum('nki,nkj->nij', c, c) / k
        ev, evec = np.linalg.eigh(C)
        self.P = P2
        self.N = np.c_[evec[:, :, 0], np.zeros(len(xy))]
        self.planarity = 1.0 - ev[:, 0] / np.maximum(ev.sum(1), 1e-12) * 2.0
        self.tree = tree
