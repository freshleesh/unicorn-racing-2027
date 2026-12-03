"""Pure geometry and event rules of the closed-loop evaluation (no ROS)."""
import math

import numpy as np

CAR_LENGTH, CAR_WIDTH = 0.58, 0.2432
CAR_CENTRE = 0.1651


def box_corners(x, y, yaw, length, width):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([(x + c * u - s * v, y + s * u + c * v)
                     for u, v in ((length / 2, width / 2), (length / 2, -width / 2),
                                  (-length / 2, -width / 2), (-length / 2, width / 2))])


def car_corners(x, y, yaw):
    return box_corners(x + CAR_CENTRE * math.cos(yaw), y + CAR_CENTRE * math.sin(yaw), yaw,
                       CAR_LENGTH, CAR_WIDTH)


def rect_gap(a, b):
    best = -1e9
    for corners in (a, b):
        for i in range(2):
            edge = corners[i + 1] - corners[i]
            axis = edge / np.linalg.norm(edge)
            pa, pb = a @ axis, b @ axis
            best = max(best, pa.min() - pb.max(), pb.min() - pa.max())
    return float(best)


def circle_gap(rect, cx, cy, radius):
    """Free distance between a rectangle (corners as from box_corners) and a circle; negative on overlap."""
    u = (rect[0] - rect[3]) / np.linalg.norm(rect[0] - rect[3])
    v = (rect[1] - rect[0]) / np.linalg.norm(rect[1] - rect[0])
    centre = rect.mean(axis=0)
    half_u = np.linalg.norm(rect[0] - rect[3]) / 2
    half_v = np.linalg.norm(rect[1] - rect[0]) / 2
    rel = np.array([cx, cy]) - centre
    du, dv = abs(rel @ u) - half_u, abs(rel @ v) - half_v
    outside = math.hypot(max(du, 0.0), max(dv, 0.0))
    return float(outside + min(max(du, dv), 0.0) - radius)


def crossing_times(t, x, y, line, reach=2.5):
    x0, y0, heading = line
    c, s = math.cos(heading), math.sin(heading)
    along = (x - x0) * c + (y - y0) * s
    across = -(x - x0) * s + (y - y0) * c
    out = []
    for i in range(len(t) - 1):
        if along[i] < 0.0 <= along[i + 1] and abs(across[i]) < reach and \
                along[i + 1] - along[i] < 1.0:          # not a respawn jump
            f = -along[i] / (along[i + 1] - along[i])
            out.append(float(t[i] + f * (t[i + 1] - t[i])))
    return out


def passes_and_flips(relative_s, lateral, clear=0.7, near=3.0, window=6.0, deadband=0.12):
    passes, flips, behind, side = 0, 0, False, 0
    for rel, lat in zip(relative_s, lateral):
        if -window < rel < -clear:
            behind = True
        if clear < rel < window and behind:
            passes += 1
            behind = False
        if abs(rel) < near:
            now = 1 if lat > deadband else (-1 if lat < -deadband else side)
            if side and now != side:
                flips += 1
            side = now
        else:
            side = 0
    return passes, flips


def stalls(t, speed, threshold=0.15, minimum=2.0):
    count, total, start = 0, 0.0, None
    for ti, v in zip(t, speed):
        if abs(v) < threshold:
            start = ti if start is None else start
        else:
            if start is not None and ti - start >= minimum:
                count += 1
                total += ti - start
            start = None
    if start is not None and t[-1] - start >= minimum:
        count += 1
        total += t[-1] - start
    return count, float(total)


def coverage(t, truth_t, max_gap=0.2):
    truth_t = np.asarray(truth_t)
    steps = np.diff(truth_t)
    after = np.clip(np.searchsorted(truth_t, t, side='right'), 1, len(truth_t) - 1)
    judged = (t >= truth_t[0]) & (t <= truth_t[-1]) & (steps[after - 1] <= max_gap)
    holes = [(float(truth_t[i]), float(steps[i])) for i in np.nonzero(steps > max_gap)[0]]
    return judged, holes
