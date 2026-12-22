import numpy as np
from synthetic import stadium

from unicorn_lane_changer.geometry import BaseLine, curvature, curvature_jacobian
from unicorn_lane_changer.lane_optimizer import DistanceField, center_offsets, make_lanes, wall_offsets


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


def test_lanes_divide_the_way_from_the_centerline_to_the_walls():
    base = BaseLine(stadium())
    field = field_around(base, 1.2)
    lanes, lower, upper, limits, _ = make_lanes(base, field, base.xy, count=5, clearance=0.27)
    assert (lanes[:-1] - lanes[1:] >= -1e-6).all()
    straight = slice(30, 50)
    np.testing.assert_allclose(lanes[:, straight], np.outer([0.8, 0.4, 0.0, -0.4, -0.8], np.ones(20)), atol=0.04)
    for d, limit in zip(lanes, limits):
        assert field(base.points(d)).min() > 0.27 - 0.03
        assert np.abs(curvature(base.points(d))).max() <= limit + 0.02
    left, right = wall_offsets(base, field)
    assert abs(np.median(left) - 1.2) < 0.05 and abs(np.median(right) - 1.2) < 0.05
    assert (left > upper).all() and (right > -lower).all()


def test_lanes_follow_the_centerline_and_not_the_raceline():
    center = BaseLine(stadium())
    s = np.arange(center.n) * 2.0 * np.pi / center.n
    raceline = BaseLine(center.points(0.3 * np.sin(2.0 * s)))
    lanes, *_ = make_lanes(raceline, field_around(center, 1.2), center.xy)
    offsets = [center.project(x, y)[1] for x, y in raceline.points(lanes[2])]
    assert np.abs(offsets).max() < 0.06


def test_center_offsets_ignore_other_parts_of_the_track():
    base = BaseLine(stadium(radius=1.0))
    np.testing.assert_allclose(center_offsets(base, base.points(np.full(base.n, 0.2)), *np.full((2, base.n), 0.7)),
                               0.2, atol=0.02)


def test_projection_keeps_to_the_hinted_part_of_the_track():
    base = BaseLine(stadium(radius=0.6))
    s, d, i = base.project(4.0, 0.7, hint=40)
    assert abs(s - 4.0) < 0.05 and abs(d - 0.7) < 0.01
