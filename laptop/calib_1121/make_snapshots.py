"""Build stationary snapshots (GL-5 scan + Mid-360 cloud, as tools/calib/collect.py saves them)
from the still moments of a bag.   python3 make_snapshots.py <bag> <out_dir>"""
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'loc2d3d'))
from common import livox_points, read_bag, stamp  # noqa: E402

bag, out = sys.argv[1], sys.argv[2]
os.makedirs(out, exist_ok=True)
imu, clouds, scans = [], [], []
for topic, _, m in read_bag(bag, ['/livox/imu', '/livox/lidar', '/scan']):
    if topic == '/livox/imu':
        w = m.angular_velocity
        imu.append((stamp(m), np.degrees(np.linalg.norm([w.x, w.y, w.z]))))
    elif topic == '/livox/lidar':
        xyz, _ = livox_points(m)
        ok = np.isfinite(xyz).all(1) & (np.linalg.norm(xyz, axis=1) > 0.1)
        clouds.append((stamp(m), xyz[ok]))
    else:
        r = np.asarray(m.ranges, dtype=float)
        scans.append((stamp(m), r, m.angle_min + np.arange(r.size) * m.angle_increment))
imu = np.array(sorted(imu))
# still = gyro magnitude averaged over 0.3 s below 2 deg/s (Mid-360 gyro noise ~1.4 deg/s), >= 0.6 s
tt = imu[:, 0]
cs = np.r_[0, np.cumsum(imu[:, 1])]
lo, hi = np.searchsorted(tt, tt - 0.15), np.searchsorted(tt, tt + 0.15)
still = (cs[hi] - cs[lo]) / np.maximum(1, hi - lo) < 2.0
wins, i = [], 0
while i < len(still):
    if still[i]:
        j = i
        while j + 1 < len(still) and still[j + 1]:
            j += 1
        if tt[j] - tt[i] >= 0.6:
            wins.append((tt[i] + 0.05, tt[j] - 0.05))
        i = j + 1
    else:
        i += 1
t0 = imu[0, 0]
print('still windows:', [(round(a - t0, 1), round(b - t0, 1)) for a, b in wins])
for n, (a, b) in enumerate(wins):
    C = [c for t, c in clouds if a <= t <= b]
    S = [(r, ang) for t, r, ang in scans if a <= t <= b]
    if len(C) < 4 or len(S) < 10:
        continue
    R = np.stack([r for r, _ in S])
    R[~np.isfinite(R)] = np.nan
    with np.errstate(all='ignore'):
        rmed = np.nanmedian(R, 0)
    path = os.path.join(out, f'snap{n}_{a - t0:.0f}s.npz')
    np.savez_compressed(path, ranges=rmed, angles=S[0][1], cloud=np.vstack(C))
    print(f'{path}: {len(C)} lidar frames, {len(S)} scans, {sum(len(c) for c in C)} points')
