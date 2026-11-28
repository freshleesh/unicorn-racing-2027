"""MicroStrain -> Mid-360 IMU rotation from one driving bag: time offset (|w| cross-correlation),
rotation (Kabsch on angular velocity), checks with gravity (still moments) and horizontal accel."""
import numpy as np
from scipy.spatial.transform import Rotation as Rot

G = 9.80665
D = np.load('../loc2d3d/data/calib_1121_imu.npz')
lv, ms = D['lv'], D['ms']
lv = lv[np.r_[True, np.diff(lv[:, 0]) > 0]]
ms = ms[np.r_[True, np.diff(ms[:, 0]) > 0]]
t = np.arange(max(lv[0, 0], ms[0, 0]) + 1, min(lv[-1, 0], ms[-1, 0]) - 1, 0.005)   # 200 Hz grid


def lp(tt, x, win=0.04):            # 40 ms moving average then resample on t
    cs = np.vstack([np.zeros(x.shape[1]), np.cumsum(x, 0)])
    lo, hi = np.searchsorted(tt, tt - win / 2), np.searchsorted(tt, tt + win / 2)
    y = (cs[hi] - cs[lo]) / np.maximum(1, hi - lo)[:, None]
    return np.stack([np.interp(t, tt, y[:, k]) for k in range(x.shape[1])], 1)


def res(a, off=0.0):
    tt = a[:, 0] + off
    return lp(tt, a[:, 1:4]), lp(tt, a[:, 4:7])


wl, al = res(lv)
al *= G                                            # Mid-360 reports g
# 1) time offset: maximise correlation of |w|
nl = np.linalg.norm(wl, axis=1)
best = None
for off in np.arange(-0.05, 0.0501, 0.0005):
    wm, _ = res(ms, off)
    c = np.corrcoef(nl, np.linalg.norm(wm, axis=1))[0, 1]
    if best is None or c > best[1]:
        best = (off, c)
off = best[0]
print(f'time offset: MicroStrain stamp + {off * 1000:+.1f} ms  (|w| correlation {best[1]:.4f})')
wm, am = res(ms, off)
# 2) Kabsch on angular velocity (samples with real rotation), R maps MicroStrain -> Mid-360
m = (np.linalg.norm(wl, axis=1) > np.radians(8)) & (np.linalg.norm(wm, axis=1) > np.radians(8))
H = wm[m].T @ wl[m]
U, S, Vt = np.linalg.svd(H)
d = np.sign(np.linalg.det(Vt.T @ U.T))
R = Vt.T @ np.diag([1, 1, d]) @ U.T
print(f'Kabsch samples {m.sum()}, singular values {np.round(S, 1)} (3rd = excitation of the weakest axis)')
resid = wl[m] - wm[m] @ R.T
print(f'gyro fit residual {np.linalg.norm(resid, axis=1).mean() / np.linalg.norm(wl[m], axis=1).mean() * 100:.1f} % of |w|')
print('R_livox<-microstrain rpy(deg):', np.round(np.degrees(Rot.from_matrix(R).as_euler('ZYX')[::-1]), 2))
# per-axis observability: rotate around each axis by 1 deg and see residual increase
for k, nm in enumerate('xyz'):
    Rp = Rot.from_rotvec(np.eye(3)[k] * np.radians(1)).as_matrix() @ R
    r1 = np.linalg.norm(wl[m] - wm[m] @ Rp.T, axis=1).mean()
    print(f'  +1 deg about livox {nm}: residual {np.linalg.norm(resid, axis=1).mean():.4f} -> {r1:.4f} rad/s')
# 3) checks: gravity at the still moments, horizontal acceleration while driving
for a, b in ((t[0], t[0] + 0.6), (t[-1] - 1.4, t[-1])):
    s = (t >= a) & (t <= b)
    gl, gm = al[s].mean(0), am[s].mean(0) @ R.T
    ang = np.degrees(np.arccos(np.clip(gl @ gm / np.linalg.norm(gl) / np.linalg.norm(gm), -1, 1)))
    print(f'gravity check {a - t[0]:5.1f}-{b - t[0]:4.1f}s: Mid-360 {np.round(gl, 2)}  MicroStrain->livox {np.round(gm, 2)}  angle {ang:.2f} deg')
# yaw from horizontal acceleration (driving): the gyro barely constrains rotation about z
hv = (np.hypot(al[:, 0], al[:, 1]) > 0.8) & (np.hypot(am[:, 0], am[:, 1]) > 0.8)
ah_l, ah_m = al[hv, :2], (am[hv] @ R.T)[:, :2]
cr = ah_m[:, 0] * ah_l[:, 1] - ah_m[:, 1] * ah_l[:, 0]
dt_ = np.einsum('ij,ij->i', ah_m, ah_l)
yaw_err = np.degrees(np.arctan2(cr, dt_))
# least squares yaw (2D Procrustes over all samples) + bootstrap spread
def procrustes(i):
    return np.degrees(np.arctan2(cr[i].sum(), dt_[i].sum()))
d_yaw = procrustes(np.arange(len(cr)))
rng = np.random.default_rng(0)
boot = [procrustes(rng.integers(0, len(cr), len(cr))) for _ in range(300)]
print(f'horizontal accel: {hv.sum()} samples, yaw correction {d_yaw:+.2f} deg (bootstrap 2-sigma +-{2 * np.std(boot):.2f}), '
      f'per-sample median {np.median(yaw_err):+.2f}, IQR {np.percentile(yaw_err, 25):+.1f}..{np.percentile(yaw_err, 75):+.1f}')
R = Rot.from_euler('z', np.radians(d_yaw)).as_matrix() @ R
print('R_livox<-microstrain (gyro tilt + accel yaw) rpy(deg):', np.round(np.degrees(Rot.from_matrix(R).as_euler('ZYX')[::-1]), 2))
resid = wl[m] - wm[m] @ R.T
print(f'gyro residual after yaw correction {np.linalg.norm(resid, axis=1).mean() / np.linalg.norm(wl[m], axis=1).mean() * 100:.1f} %')
np.save('R_livox_ms.npy', R)
np.save('time_offset_ms.npy', off)
