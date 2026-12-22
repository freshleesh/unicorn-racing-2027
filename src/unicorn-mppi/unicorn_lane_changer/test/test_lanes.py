import numpy as np
from synthetic import lanes as straight_lanes
from synthetic import RESOLUTION, stadium, track_around

from unicorn_lane_changer.geometry import BaseLine, curvature, curvature_jacobian
from unicorn_lane_changer.lane_optimizer import DistanceField, body_gap, make_lanes, wall_offsets
from unicorn_lane_changer.transition import Reference, TransitionConfig, plan_change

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
    field = DistanceField(*track_around(base, 1.0))
    lanes, lower, upper, limits = make_lanes(base, field, clearance=0.3)
    assert (lanes[:-1] - lanes[1:] >= -1e-6).all()
    np.testing.assert_allclose((lanes[:-1] - lanes[1:])[:, 30:50], 0.35, atol=0.06)
    for d, limit in zip(lanes, limits):
        assert field(base.points(d)).min() > 0.3 - 0.03
        assert np.abs(curvature(base.points(d))).max() <= limit + 0.02
    left, right = wall_offsets(base, field)
    assert abs(np.median(left) - 1.0) < 0.05 and abs(np.median(right) - 1.0) < 0.05
    assert (left > upper).all() and (right > -lower).all()


def test_lanes_go_around_the_end_of_a_thin_island():
    # a wall of 0.3 m between two straights: the raceline swings wide around its ends
    x, y = np.meshgrid(np.arange(-3.0, 13.0, RESOLUTION) + RESOLUTION / 2,
                       np.arange(-3.0, 3.0, RESOLUTION) + RESOLUTION / 2)
    to_island = np.hypot(x - np.clip(x, 0.0, 10.0), y)
    free = (to_island > 0.15) & (to_island < 2.2)
    n = np.linspace(0.0, 2.0 * np.pi, 280, endpoint=False)
    base = BaseLine(np.column_stack([5.0 - 6.0 * np.cos(n), -1.3 * np.sin(n)]))
    field = DistanceField(free, RESOLUTION, (-3.0, -3.0))
    lanes, *_ = make_lanes(base, field)
    assert min(body_gap(field, base.points(d)).min() for d in lanes) > 0.02


def test_a_sharp_bend_of_a_lane_does_not_allow_sharp_changes_elsewhere():
    tracks = straight_lanes(1.2)
    kappa = tracks.kappa.copy()
    kappa[:, tracks.base.ahead(0.0) > 20.0] = 5.0
    tracks.kappa = kappa
    config = TransitionConfig(length=0.8)
    reference = plan_change(tracks, Reference(tracks.d[1], tracks.v[1]), 5, 2.0, 1.2, 1.0, config)
    ahead = tracks.base.ahead(2.0)
    bend = np.abs(curvature(tracks.base.points(reference.d)))[ahead < reference.length]
    assert reference.length > 1.5 and bend.max() <= config.kappa_max + 0.02


def test_projection_keeps_to_the_hinted_part_of_the_track():
    base = BaseLine(stadium(radius=0.6))
    s, d, i = base.project(4.0, 0.7, hint=40)
    assert abs(s - 4.0) < 0.05 and abs(d - 0.7) < 0.01
