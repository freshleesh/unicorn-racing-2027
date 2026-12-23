"""Occupied points of an obstacle map -> few small circles for the planner. No ROS."""
import numpy as np


def cloud_xy(data, step, offsets, big_endian=False):
    """(n, 2) finite float32 points of a PointCloud2 buffer; `offsets` are those of x and y in a point."""
    raw = np.frombuffer(data, np.uint8)
    raw = raw[:len(raw) // step * step].reshape(-1, step)
    kind = '>f4' if big_endian else '<f4'
    xy = np.column_stack([raw[:, k:k + 4].copy().view(kind)[:, 0] for k in offsets]).astype(float)
    return xy[np.isfinite(xy).all(axis=1)]


def circles(points, cell=0.1):
    """(x, y, radius) around the points of every occupied cell of `cell` m; together they cover all points."""
    if not len(points):
        return []
    points = np.asarray(points, float)
    _, which = np.unique(np.floor(points / cell).astype(int), axis=0, return_inverse=True)
    which = which.reshape(-1)
    count = np.bincount(which)
    centre = np.column_stack([np.bincount(which, points[:, k]) / count for k in (0, 1)])
    radius = np.zeros(len(count))
    np.maximum.at(radius, which, np.hypot(*(points - centre[which]).T))
    return [(float(x), float(y), float(r)) for (x, y), r in zip(centre, radius)]


def widen(found, radius, to_wall, wall=0.1, link=0.2):
    """`found` (x, y, radius) with every object smaller than `radius` replaced by one circle of `radius` [m].

    The lidar sees only part of a far object. Circles up to `link` [m] apart are one object. Those nearer than `wall`
    to a wall (`to_wall`: points -> distance) stay as they are, or walls seen a little off would close narrow places."""
    if not found or radius <= 0.0:
        return found
    all_ = np.asarray(found, float)
    inside = to_wall(all_[:, :2]) >= wall
    out, rest = [tuple(c) for c in all_[~inside].tolist()], all_[inside]
    while len(rest):
        member = np.zeros(len(rest), bool)
        new = np.arange(len(rest)) == 0
        while new.any():
            member |= new
            apart = np.hypot(*(rest[:, None, :2] - rest[None, new, :2]).transpose(2, 0, 1))
            new = (apart <= link).any(axis=1) & ~member
        group, rest = rest[member], rest[~member]
        centre = (group[:, :2].min(axis=0) + group[:, :2].max(axis=0)) / 2.0
        if (np.hypot(*(group[:, :2] - centre).T) + group[:, 2]).max() < radius:
            out.append((float(centre[0]), float(centre[1]), radius))
        else:
            out += [tuple(c) for c in group.tolist()]
    return out


class Sightings:
    """Which obstacles of a map that remembers them the lidar has seen on this lap.

    The map keeps an obstacle until the lidar sees through its place, so one that was taken away is still there a
    lap later. `forget` [m] driven since the last sighting makes it count as not seen."""

    def __init__(self, forget, margin=0.15):
        self.forget, self.margin = forget, margin
        self.seen = {}              # 0.2 m cell of a sighting -> (x, y, radius, distance driven then)

    def update(self, visible, driven):
        """`visible`: (x, y, radius) of the obstacles the lidar hits now."""
        for x, y, radius in visible:
            self.seen[round(x / 0.2), round(y / 0.2)] = (x, y, radius, driven)
        self.seen = {k: v for k, v in self.seen.items() if driven - v[3] <= self.forget}

    def filter(self, obstacles):
        """The (x, y, radius) that lie in an obstacle seen lately."""
        if not obstacles or not self.seen:
            return []
        points, seen = np.asarray(obstacles, float), np.array([v[:3] for v in self.seen.values()])
        distance = np.hypot(points[:, None, 0] - seen[:, 0], points[:, None, 1] - seen[:, 1])
        return [o for o, k in zip(obstacles, (distance <= seen[:, 2] + self.margin).any(axis=1)) if k]
