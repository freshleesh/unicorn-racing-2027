"""Roll/pitch from raw IMU (gyro + accelerometer) with wheel-speed aided gravity, no magnetometer.

Mahony-style complementary filter in the base frame:
  - integrate the gyro (rotation),
  - gravity reference = accelerometer - vehicle acceleration, where the vehicle acceleration is
    taken from the wheel speed: [dv/dt, v*wz, 0] (longitudinal, centripetal),
  - correct only roll/pitch (yaw is free and unused), skip corrections when the corrected
    accelerometer magnitude is far from g (bumps, slip),
  - slow gyro-bias estimate (integral term).
"""
import numpy as np
from scipy.spatial.transform import Rotation as Rot

G = 9.80665


def estimate_attitude(t, gyro_b, acc_b, odom_t, odom_v, kp=0.5, ki=0.02, gate=1.5):
    """t: (N,), gyro_b/acc_b: (N,3) in base frame. Returns roll, pitch (rad) arrays."""
    o = np.argsort(t, kind='stable')
    t, gyro_b, acc_b = t[o], gyro_b[o], acc_b[o]
    keep = np.concatenate([[True], np.diff(t) > 0])            # drop duplicate stamps
    t, gyro_b, acc_b = t[keep], gyro_b[keep], acc_b[keep]
    # wheel speed and its derivative on the IMU timeline (0.3 s smoothing for the derivative)
    v = np.interp(t, odom_t, odom_v)
    dt_med = np.median(np.diff(t))
    k = max(3, int(0.3 / dt_med))
    vs = np.convolve(v, np.ones(k) / k, 'same')
    vdot = np.gradient(vs, t)
    R = np.eye(3)                       # world <- base
    bias = np.zeros(3)
    roll = np.zeros(len(t))
    pitch = np.zeros(len(t))
    # initialise from the first 0.5 s of accelerometer (car standing still)
    n0 = max(1, int(0.5 / dt_med))
    g0 = acc_b[:n0].mean(0)
    r0, p0 = np.arctan2(g0[1], g0[2]), np.arctan2(-g0[0], np.hypot(g0[1], g0[2]))
    R = Rot.from_euler('ZYX', [0, p0, r0]).as_matrix()
    used = 0
    for i in range(len(t)):
        dt = t[i] - t[i - 1] if i else dt_med
        if dt <= 0 or dt > 0.1:
            dt = dt_med
        w = gyro_b[i] - bias
        a_kin = np.array([vdot[i], v[i] * w[2], 0.0])          # vehicle accel in base
        f = acc_b[i] - a_kin                                    # ~ gravity reaction in base
        corr = np.zeros(3)
        if abs(np.linalg.norm(f) - G) < gate:
            g_meas = f / np.linalg.norm(f)
            g_est = R.T @ np.array([0.0, 0.0, 1.0])             # world up seen in base
            e = np.cross(g_meas, g_est)
            e[2] = 0.0                                          # roll/pitch only
            corr = kp * e
            bias -= ki * e * dt
            used += 1
        R = R @ Rot.from_rotvec((w + corr) * dt).as_matrix()
        y, p, r = Rot.from_matrix(R).as_euler('ZYX')
        roll[i], pitch[i] = r, p
    return t, roll, pitch, used / len(t)
