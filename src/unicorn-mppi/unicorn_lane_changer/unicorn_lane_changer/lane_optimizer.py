"""Lanes parallel to the track centerline, changed by a QP only where the car could not drive them."""
import numpy as np
import quadprog

from unicorn_lane_changer.geometry import curvature, curvature_jacobian, steps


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


def limit_slope(values, base, slope):
    """Largest function below `values` whose change per metre is at most `slope` (closed line)."""
    gap = np.abs(base.s[:, None] - base.s[None, :])
    gap = np.minimum(gap, base.length - gap)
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


def wall_offsets(base, field, step=0.01, limit=3.0):
    """Offsets of the first wall left and right of the base line, measured along its normals."""
    offsets = np.arange(0.0, limit + step, step)
    out = []
    for side in (1.0, -1.0):
        free = field(base.xy[:, None, :] + side * offsets[None, :, None] * base.normal[:, None, :]) > 0.0
        free[:, 0] = True
        count = np.where(free.all(axis=1), free.shape[1], np.argmin(free, axis=1))
        out.append(limit_slope(offsets[count - 1], base, 1.0))
    return out[0], out[1]


def solve_lane(base, target, lower, upper, kappa_max, weight, iterations=30, trust=0.15, tolerance=1e-3):
    """min sum(kappa^2 + weight (d - target)^2) ds, lower <= d <= upper, |kappa| <= kappa_max.

    The curvature is linearized again around every solution. Returns d and the curvature limit
    used: it is raised in 5 % steps where the corridor admits no line within kappa_max.
    """
    n = base.n
    d = np.clip(np.zeros(n), lower, upper)
    limit = kappa_max
    eye = np.eye(n)
    for _ in range(iterations):
        xy = base.points(d)
        kappa, jac = curvature(xy), curvature_jacobian(xy, base.normal)
        ds = steps(xy)[:, None]
        hessian = 2.0 * (jac.T @ (jac * ds) + weight * np.diag(ds[:, 0])) + 1e-9 * eye
        rest = kappa - jac @ d
        gradient = -2.0 * (jac.T @ (rest * ds[:, 0])) + 2.0 * weight * ds[:, 0] * target
        low, high = np.maximum(lower, d - trust), np.minimum(upper, d + trust)
        constraints = np.vstack([eye, -eye, jac, -jac]).T
        while True:
            b = np.concatenate([low, -high, -limit - rest, -limit + rest])
            try:
                new = quadprog.solve_qp(hessian, gradient, constraints, b)[0]
                break
            except ValueError:
                limit *= 1.05
                if limit > 5.0 * kappa_max:
                    raise RuntimeError('no line fits the corridor')
        change = np.abs(new - d).max()
        d = np.clip(new, lower, upper)
        if change < tolerance:
            break
    return d, limit


def center_offsets(base, center, left, right):
    """Where the normals of the base line cross the centerline (closed polyline), between the walls."""
    start, along = center, np.roll(center, -1, axis=0) - center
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
        raise RuntimeError('the centerline does not run along the raceline')
    return np.interp(base.s, base.s[known], out[known], period=base.length)


def lane_targets(center, left, right, count):
    """The centerline in the middle, the others dividing the way from it to each wall evenly."""
    middle = (count - 1) / 2.0
    shares = (middle - np.arange(count)) / (middle + 1.0)
    return np.array([center + f * (left - center if f > 0.0 else right + center) for f in shares])


def make_lanes(base, field, center, count=5, clearance=0.29, slope=1.0, kappa_max=0.9, weight=100.0):
    """Offsets of `count` lanes, lane 1 leftmost, the corridor (lower, upper) of the car centre, the curvature
    limits used and the undisturbed targets. `center` holds the points of the centerline."""
    left, right = reach(base, field, clearance)
    upper, lower = limit_slope(left, base, slope), -limit_slope(right, base, slope)
    walls = wall_offsets(base, field)
    targets = lane_targets(center_offsets(base, center, *walls), *walls, count)
    kappa_max = max(kappa_max, float(np.abs(curvature(base.xy)).max()))
    lanes, limits = [], []
    for target in targets:
        # the previous lane bounds this one, so lanes may touch but never cross
        ceiling = lanes[-1] if lanes else upper
        d, used = solve_lane(base, target, lower, ceiling, kappa_max, weight)
        lanes.append(d)
        limits.append(used)
    return np.array(lanes), lower, upper, limits, targets
