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
