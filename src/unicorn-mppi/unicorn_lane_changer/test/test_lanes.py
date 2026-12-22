import numpy as np
from synthetic import stadium

from unicorn_lane_changer.geometry import BaseLine, curvature, curvature_jacobian
from unicorn_lane_changer.lane_optimizer import DistanceField, make_lanes, wall_offsets


def field_around(base, half_width, resolution=0.05):
    low = base.xy.min(axis=0) - 2.0
    shape = np.ceil((base.xy.max(axis=0) + 2.0 - low) / resolution).astype(int)
    x = low[0] + (np.arange(shape[0]) + 0.5) * resolution
    y = low[1] + (np.arange(shape[1]) + 0.5) * resolution
    gx, gy = np.meshgrid(x, y)
    distance = np.min(np.hypot(gx[..., None] - base.xy[:, 0], gy[..., None] - base.xy[:, 1]), axis=-1)
    return DistanceField(distance < half_width, resolution, low)


def test_curvature_jacobian_matches_finite_differences():
    base = BaseLine(stadium(step=0.3))
    d = 0.2 * np.sin(np.arange(base.n) * 0.3)
    jac = curvature_jacobian(base.points(d), base.normal)
    for j in (0, 7, base.n - 1):
        e = np.zeros(base.n)
        e[j] = 1e-6
        numeric = (curvature(base.points(d + e)) - curvature(base.points(d - e))) / 2e-6
        np.testing.assert_allclose(jac[:, j], numeric, atol=1e-5)


def test_lanes_are_ordered_even_and_clear_of_the_walls():
    base = BaseLine(stadium())
    field = field_around(base, 1.0)
    lanes, lower, upper, limits = make_lanes(base, field, count=5, clearance=0.3, weight=4.0)
    assert (lanes[:-1] - lanes[1:] >= -1e-6).all()
    straight = slice(30, 50)
    gaps = (lanes[:-1] - lanes[1:])[:, straight]
    np.testing.assert_allclose(gaps, 0.35, atol=0.06)
    for d, limit in zip(lanes, limits):
        assert field(base.points(d)).min() > 0.3 - 0.03
        assert np.abs(curvature(base.points(d))).max() <= limit + 0.02
    left, right = wall_offsets(base, field)
    assert abs(np.median(left) - 1.0) < 0.05 and abs(np.median(right) - 1.0) < 0.05
    assert (left > upper).all() and (right > -lower).all()


def test_projection_keeps_to_the_hinted_part_of_the_track():
    base = BaseLine(stadium(radius=0.6))
    s, d, i = base.project(4.0, 0.7, hint=40)
    assert abs(s - 4.0) < 0.05 and abs(d - 0.7) < 0.01
