"""The present reference as a local path: the columns of ur_msgs/Wpnt and the part of them ahead of the car."""
import numpy as np

from unicorn_lane_changer.geometry import curvature, heading, steps

BEHIND = 0.5    # [m] the path starts this far behind the car, so that the car is never before its first point


def path_columns(lanes, reference):
    """Wpnt fields of the whole closed line, one value per station of the raceline."""
    d = reference.d
    xy = lanes.base.points(d)
    if lanes.raceline_kappa is not None and not d.any():
        kappa = lanes.raceline_kappa
    else:
        kappa = curvature(xy)
        # the raceline file has 0.1 mm steps, which second differences turn into point-to-point noise
        kappa = (np.roll(kappa, 1) + 2.0 * kappa + np.roll(kappa, -1)) / 4.0
    v = reference.v
    return {'s_m': lanes.base.s, 'd_m': d, 'x_m': xy[:, 0], 'y_m': xy[:, 1],
            'd_left': np.maximum(lanes.wall_left - d, 0.0), 'd_right': np.maximum(lanes.wall_right + d, 0.0),
            'psi_rad': heading(xy), 'kappa_radpm': kappa, 'vx_mps': v,
            'ax_mps2': (np.roll(v, -1) ** 2 - v ** 2) / (2.0 * steps(xy))}


def stations_ahead(base, s, length):
    """Indices of the stations from BEHIND the car on, over `length` but never so far that the path meets itself."""
    ahead = base.ahead(s - BEHIND)
    first = int(np.argmin(ahead))
    count = int(np.count_nonzero(ahead <= min(BEHIND + length, 0.9 * base.length)))
    return (first + np.arange(count)) % base.n
