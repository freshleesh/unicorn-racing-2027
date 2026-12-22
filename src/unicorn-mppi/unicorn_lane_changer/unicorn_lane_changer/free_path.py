"""A way through the free space beside an obstacle, not bound to the lanes. No ROS.

A beam search over constant-curvature arcs from the car. It keeps the paths with the most room; when nothing
fits, the one that touches the obstacle least. Walls are never crossed.
"""
from dataclasses import dataclass

import numpy as np

from unicorn_lane_changer.geometry import wrap_angle

CELL = 0.05             # [m]
EFFORT = 0.015          # score per metre and curvature squared
ARC, STEPS = 0.4, 3     # [m] length of an arc, points checked on it
TURNS = 7               # curvatures tried
WIDTH = 400             # states kept after every arc
SAME = (0.1, 0.1, 0.06)   # [m, m, rad] closer states count as one; at 4 m/s an arc turns by 0.03 to 0.1 rad
CONTACT = 3.0           # score per metre driven in contact: the shortest contact wins, not the first
SCRAPE = -0.03          # [m] the walls are cells of 0.05 m; a plan may touch the last one


@dataclass
class Path:
    xy: np.ndarray      # rear axle, every ARC / STEPS, the car first
    yaw: np.ndarray
    room: float         # [m] smallest distance of the outline to an obstacle or a wall; negative = contact


class FreeSpace:
    """Distances to walls and obstacles around the car."""

    def __init__(self, field, obstacles, centre, reach):
        from scipy.ndimage import distance_transform_edt
        self.low = np.asarray(centre, float) - reach
        n = int(2.0 * reach / CELL)
        axis = (np.arange(n) + 0.5) * CELL
        free = np.ones((n, n), bool)
        for x, y, radius in obstacles:
            col, row = x - self.low[0], y - self.low[1]
            r = max(radius, 0.5 * CELL)
            i0, i1 = np.searchsorted(axis, (row - r - CELL, row + r + CELL))
            j0, j1 = np.searchsorted(axis, (col - r - CELL, col + r + CELL))
            if i0 < i1 and j0 < j1:
                inside = np.hypot(axis[j0:j1] - col, axis[i0:i1, None] - row) <= r
                free[i0:i1, j0:j1] &= ~inside
        box = distance_transform_edt(free) * CELL if not free.all() else np.full((n, n), 2.0 * reach)
        row = ((axis + self.low[1] - field.origin[1]) / field.resolution).astype(int) + 1
        col = ((axis + self.low[0] - field.origin[0]) / field.resolution).astype(int) + 1
        wall = field.edt[np.ix_(row.clip(0, field.edt.shape[0] - 1), col.clip(0, field.edt.shape[1] - 1))]
        wall = wall - 0.5 * field.resolution
        # -inf: behind a wall
        self.room = np.where(wall > SCRAPE, np.minimum(box - 0.5 * CELL, np.maximum(wall, 0.0)), -np.inf).ravel()
        self.n = n

    def __call__(self, x, y):
        """[m] to the nearest wall or obstacle, not below about 0; -inf behind a wall."""
        i = ((y - self.low[1]) * (1.0 / CELL)).astype(np.int32).clip(0, self.n - 1)
        j = ((x - self.low[0]) * (1.0 / CELL)).astype(np.int32).clip(0, self.n - 1)
        return self.room[i * self.n + j]


def outline(front, rear, half_width):
    return np.array([(a, b) for a in (-rear, 0.5 * (front - rear), front) for b in (-half_width, half_width)]
                    + [(front, 0.0)])


def search(space, base, start, kappa0, allowed, until, car, roomy):
    """The best Path from `start` (x, y, yaw) past the station `until` [m ahead], or None.

    `allowed(distance)` is the curvature the car can drive after that distance, `car` are the outline points."""
    x, y, yaw = start
    s0 = base.project(x, y)[0]
    ahead = base.ahead(s0)
    near = np.flatnonzero((ahead < until + 3.0) | (ahead > base.length - 0.5))
    station = np.where(ahead[near] > base.length / 2.0, ahead[near] - base.length, ahead[near])

    def advance(state, kappa, length, count):
        """Moves the states along arcs: (points, smallest distance of the outline,
        share of the points in contact)."""
        ds, points = length / count, np.empty((len(state), count, 3))
        px, py, pyaw = state.T
        gap, contact = np.full(len(state), np.inf), np.zeros(len(state))
        for m in range(count):
            middle = pyaw + 0.5 * kappa * ds
            px, py, pyaw = px + ds * np.cos(middle), py + ds * np.sin(middle), pyaw + kappa * ds
            cos, sin = np.cos(pyaw)[:, None], np.sin(pyaw)[:, None]
            here = space(px[:, None] + car[:, 0] * cos - car[:, 1] * sin,
                         py[:, None] + car[:, 0] * sin + car[:, 1] * cos)
            gap = np.minimum(gap, here.min(axis=1))
            contact += (here < 0.0).mean(axis=1)
            points[:, m] = np.column_stack([px, py, pyaw])
        return points, gap, contact / count

    state = np.array([[x, y, yaw]])
    track = np.array([[[x, y, yaw]]])
    room, effort, kappa = np.array([np.inf]), np.zeros(1), np.array([kappa0])
    best, best_score = None, -np.inf
    driven = 0.0
    while driven < until + 2.0:
        limit = allowed(driven)
        turn = np.linspace(-limit, limit, TURNS)
        which, k = np.repeat(np.arange(len(state)), TURNS), np.tile(turn, len(state))
        points, gap, contact = advance(state[which], k, ARC, STEPS)
        driven += ARC
        used = np.flatnonzero(np.isfinite(gap))
        if not len(used):
            break
        points, which, k, gap = points[used], which[used], k[used], np.minimum(gap[used], room[which[used]])
        new = points[:, -1]
        # lock to lock takes the steering longer than one arc
        cost = effort[which] + ARC * (k ** 2 + 0.3 * (k - kappa[which]) ** 2)
        cost += CONTACT / EFFORT * ARC * contact[used]
        squared = (new[:, None, 0] - base.xy[near, 0]) ** 2 + (new[:, None, 1] - base.xy[near, 1]) ** 2
        at = squared.argmin(axis=1)
        distance = np.sqrt(squared[np.arange(len(at)), at])
        turned = wrap_angle(new[:, 2] - base.psi[near][at])
        keep = np.flatnonzero(np.abs(turned) < 1.3)
        score = np.minimum(gap, roomy) - EFFORT * cost
        done = keep[(station[at[keep]] >= until) & (np.abs(turned[keep]) < 0.6)]
        if len(done):
            final = score[done] - 0.05 * np.abs(turned[done]) - 0.02 * distance[done]
            i = int(np.argmax(final))
            if final[i] > best_score:
                j, best_score = done[i], final[i]
                points_ = np.concatenate([track[which[j]], points[j]])
                best = Path(points_[:, :2], points_[:, 2], float(gap[j]))
        keep = keep[station[at[keep]] < until + 0.5]
        if not len(keep):
            break
        # of similar states the best one, then the best ones that get anywhere
        keep = keep[np.argsort(-(score[keep] + 0.01 * station[at[keep]]))]
        cell = np.round((new[keep] - state[0]) / SAME).astype(np.int64) + 512
        _, single = np.unique(cell @ (1 << 20, 1 << 10, 1), return_index=True)
        keep = keep[np.sort(single)[:WIDTH]]
        state, room, effort, kappa = new[keep], gap[keep], cost[keep], k[keep]
        track = np.concatenate([track[which[keep]], points[keep]], axis=1)
    return best


def offsets(base, xy, s0):
    """(stations ahead of s0, offsets from the base line) of a path that starts at station s0; stations ascend."""
    ahead, out, index = [], [], None
    for x, y in xy:
        s, d, index = base.project(x, y, index, window=8)
        ahead.append((s - s0 + 0.5 * base.length) % base.length - 0.5 * base.length)
        out.append(d)
    ahead, out = np.array(ahead), np.array(out)
    forward = np.concatenate([[True], ahead[1:] > np.maximum.accumulate(ahead)[:-1] + 1e-3])
    return ahead[forward], out[forward]


def join(stations, d0, slope0, length):
    """Offsets that start with d0 and slope0 and are zero with zero slope after `length`."""
    u = np.clip(stations / length, 0.0, 1.0)
    value = 1.0 - u ** 3 * (10.0 - 15.0 * u + 6.0 * u ** 2)
    slope = length * (u - 6.0 * u ** 3 + 8.0 * u ** 4 - 3.0 * u ** 5)
    return d0 * value + slope0 * slope
