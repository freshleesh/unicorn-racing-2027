"""The room beside the raceline, and lanes as offsets from it."""
import numpy as np

from unicorn_lane_changer.geometry import curvature, heading
from unicorn_lane_changer.lane_shapes import FRONT, HALF_WIDTH, REAR, Track, lane_lines


class DistanceField:
    """Distance to the nearest non-drivable cell. free[row 0] is the bottom row of the map."""

    def __init__(self, free, resolution, origin):
        from scipy.ndimage import distance_transform_edt
        self.edt = distance_transform_edt(np.pad(free, 1)) * resolution
        self.resolution, self.origin = resolution, origin

    def __call__(self, points):
        from scipy.ndimage import map_coordinates
        p = np.asarray(points, float)
        col = (p[..., 0] - self.origin[0]) / self.resolution + 0.5
        row = (p[..., 1] - self.origin[1]) / self.resolution + 0.5
        # half a cell: the transform measures to the centre of the blocked cell
        return map_coordinates(self.edt, [row, col], order=1, mode='nearest') - 0.5 * self.resolution


def body_gap(field, xy):
    """[m] car outline to the nearest wall at every point of a closed line."""
    yaw = heading(xy)
    along, across = np.column_stack([np.cos(yaw), np.sin(yaw)]), np.column_stack([-np.sin(yaw), np.cos(yaw)])
    return np.min([field(xy + a * along + b * across) for a in np.linspace(-REAR, FRONT, 9)
                   for b in (-HALF_WIDTH, HALF_WIDTH)], axis=0)


def limit_slope(values, base, slope):
    """Largest function below `values` whose change per metre is at most `slope` (closed line)."""
    gap = np.abs(base.s[:, None] - base.s[None, :])
    gap = np.minimum(gap, base.length - gap)
    if np.isinf(slope):
        return values
    return np.min(values[None, :] + slope * gap, axis=1)


def reach(base, field, clearance, step=0.01, limit=3.0, fold=0.8):
    """How far a point can move left and right of the base line with `clearance` to every wall.

    Where the base line itself is closer than that, its own clearance is used, so 0 is always allowed.
    """
    offsets = np.arange(0.0, limit + step, step)
    need = np.minimum(clearance, field(base.xy) - 1e-6)
    kappa = curvature(base.xy)
    out = []
    for side in (1.0, -1.0):
        points = base.xy[:, None, :] + side * offsets[None, :, None] * base.normal[:, None, :]
        ok = field(points) >= need[:, None]
        ok[:, 0] = True
        count = np.where(ok.all(axis=1), ok.shape[1], np.argmin(ok, axis=1))
        far = offsets[count - 1]
        # normals cross at the centre of curvature
        toward = np.maximum(side * kappa, 1e-6)
        out.append(np.minimum(far, fold / toward))
    return out[0], out[1]


def wall_offsets(base, field, step=0.01, limit=3.0, slope=1.0):
    """Offsets of the first wall left and right of the base line, measured along its normals."""
    offsets = np.arange(0.0, limit + step, step)
    out = []
    for side in (1.0, -1.0):
        free = field(base.xy[:, None, :] + side * offsets[None, :, None] * base.normal[:, None, :]) > 0.0
        free[:, 0] = True
        count = np.where(free.all(axis=1), free.shape[1], np.argmin(free, axis=1))
        out.append(limit_slope(offsets[count - 1], base, slope))
    return out[0], out[1]


def line_offsets(base, line, left, right):
    """Where the normals of the base line cross another closed line, between the walls."""
    start, along = line, np.roll(line, -1, axis=0) - line
    out = np.full(base.n, np.nan)
    for i in range(base.n):
        rel, normal = start - base.xy[i], base.normal[i]
        cross = along[:, 0] * normal[1] - along[:, 1] * normal[0]
        safe = np.where(np.abs(cross) < 1e-9, np.inf, cross)
        on_segment = (rel[:, 1] * normal[0] - rel[:, 0] * normal[1]) / safe
        offset = (along[:, 0] * rel[:, 1] - along[:, 1] * rel[:, 0]) / safe
        hit = (on_segment >= 0.0) & (on_segment <= 1.0) & np.isfinite(safe) & (offset > -right[i]) & (offset < left[i])
        if hit.any():
            out[i] = offset[hit][np.argmin(np.abs(offset[hit]))]
    known = np.isfinite(out)
    if not known.any():
        raise RuntimeError('the line does not run along the raceline')
    return np.interp(base.s, base.s[known], out[known], period=base.length)


def make_lanes(base, free, resolution, origin, count=5, body_gap=0.05, smoothing=0.7, slope=1.0):
    """Offsets of `count` lanes, lane 1 leftmost, and the corridor (lower, upper) of the car centre."""
    field = DistanceField(free, resolution, origin)
    # beside the end of an island the wall jumps away, and the lanes with it
    walls = wall_offsets(base, field, slope=np.inf)
    lanes = []
    for line in lane_lines(Track(free, resolution, origin, base.xy), count, body_gap, smoothing):
        d = line_offsets(base, line, *walls)
        gap = max(np.min(np.hypot(*(base.points(d) - p).T)) for p in line)
        if gap > 0.3:
            raise RuntimeError(f'lane {len(lanes) + 1} cannot be written as offsets from the raceline ({gap:.2f} m off)')
        # lanes may touch but never cross
        lanes.append(np.minimum(d, lanes[-1]) if lanes else d)
    left, right = reach(base, field, HALF_WIDTH + body_gap)
    upper = np.maximum(limit_slope(left, base, slope), lanes[0])
    lower = np.minimum(-limit_slope(right, base, slope), lanes[-1])
    return np.array(lanes), lower, upper
