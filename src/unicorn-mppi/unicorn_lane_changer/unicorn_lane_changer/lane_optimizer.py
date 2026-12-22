"""The room beside the raceline and the iterative QP (minimum curvature) that lays parallel lanes into it."""
import numpy as np

from unicorn_lane_changer.geometry import curvature, curvature_jacobian, heading, steps

FRONT, REAR, HALF_WIDTH = 0.455, 0.125, 0.122   # [m] car outline from the rear axle centre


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
    import quadprog     # only for making lanes; the car reads the files without it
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


def make_lanes(base, field, count=5, clearance=0.27, slope=0.3, kappa_max=0.9, weight=4.0):
    """Offsets of `count` lanes, lane 1 leftmost, and the corridor (lower, upper) of the car centre."""
    left, right = reach(base, field, clearance)
    upper, lower = limit_slope(left, base, slope), -limit_slope(right, base, slope)
    kappa_max = max(kappa_max, float(np.abs(curvature(base.xy)).max()))
    lanes, limits = [], []
    for i in range(count):
        share = i / (count - 1)
        # the previous lane bounds this one, so lanes may touch but never cross
        ceiling = lanes[-1] if lanes else upper
        d, used = solve_lane(base, upper + share * (lower - upper), lower, ceiling, kappa_max, weight)
        lanes.append(d)
        limits.append(used)
    return np.array(lanes), lower, upper, limits
