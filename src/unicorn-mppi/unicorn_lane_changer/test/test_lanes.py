import numpy as np
import pytest
from synthetic import lanes as straight_lanes
from synthetic import RESOLUTION, stadium, track_around

from unicorn_lane_changer.geometry import BaseLine, curvature
from unicorn_lane_changer.lane_optimizer import DistanceField, body_gap, line_offsets, make_lanes, wall_offsets
from unicorn_lane_changer.lane_shapes import resample
from unicorn_lane_changer.transition import Reference, TransitionConfig, plan_change

def test_lanes_divide_the_way_from_the_centerline_to_the_walls():
    base = BaseLine(stadium())
    track = track_around(base, 1.2)
    lanes, lower, upper = make_lanes(base, *track)
    assert (lanes[:-1] - lanes[1:] >= 0.0).all()
    straight = slice(30, 50)
    np.testing.assert_allclose(lanes[:, straight], np.outer([0.8, 0.4, 0.0, -0.4, -0.8], np.ones(20)), atol=0.05)
    assert (upper >= lanes[0]).all() and (lower <= lanes[-1]).all()
    left, right = wall_offsets(base, DistanceField(*track))
    assert abs(np.median(left) - 1.2) < 0.05 and abs(np.median(right) - 1.2) < 0.05


@pytest.mark.parametrize('direction', [1, -1])
def test_lanes_follow_the_track_and_not_the_raceline(direction):
    center = BaseLine(stadium()[::direction])
    s = np.arange(center.n) * 2.0 * np.pi / center.n
    raceline = BaseLine(center.points(0.3 * np.sin(2.0 * s)))
    lanes, *_ = make_lanes(raceline, *track_around(center, 1.2))
    offsets = np.array([center.project(x, y)[1] for x, y in raceline.points(lanes[2])])
    assert np.abs(offsets).max() < 0.1
    # lane 1 is the left one in driving direction
    assert np.median([center.project(x, y)[1] for x, y in raceline.points(lanes[0])]) > 0.6


def test_lanes_keep_off_a_wall_that_sticks_out():
    base = BaseLine(stadium())
    free, resolution, origin = track_around(base, 0.8)
    for side in (1.0, -1.0):
        blocked = free.copy()
        for d in np.arange(0.35, 1.2, 0.02):
            x, y = base.xy[40] + side * d * base.normal[40]
            column, row = int((x - origin[0]) / resolution), int((y - origin[1]) / resolution)
            blocked[row - 1:row + 2, column - 1:column + 2] = False
        lanes, *_ = make_lanes(base, blocked, resolution, origin)
        field = DistanceField(blocked, resolution, origin)
        assert min(body_gap(field, base.points(d)).min() for d in lanes) > 0.03


def test_outer_lanes_keep_to_the_walls_where_the_track_is_narrow():
    base = BaseLine(stadium())
    lanes, *_ = make_lanes(base, *track_around(base, 0.6))
    np.testing.assert_allclose(lanes[[0, -1], 30:50], np.outer([0.43, -0.43], np.ones(20)), atol=0.04)


def test_lanes_go_around_the_end_of_a_thin_island():
    # a wall of 0.3 m between two straights: the raceline swings wide around its ends, lane 1 does not
    x, y = np.meshgrid(np.arange(-3.0, 13.0, RESOLUTION) + RESOLUTION / 2, np.arange(-3.0, 3.0, RESOLUTION) + RESOLUTION / 2)
    to_island = np.hypot(x - np.clip(x, 0.0, 10.0), y)
    free = (to_island > 0.15) & (to_island < 2.2)
    n = np.linspace(0.0, 2.0 * np.pi, 280, endpoint=False)
    base = BaseLine(resample(np.column_stack([5.0 - 6.0 * np.cos(n), -1.3 * np.sin(n)]), 0.1))
    origin = (-3.0, -3.0)
    lanes, *_ = make_lanes(base, free, RESOLUTION, origin)
    field = DistanceField(free, RESOLUTION, origin)
    assert min(body_gap(field, base.points(d)).min() for d in lanes) > 0.02


def test_a_track_that_is_not_a_ring_is_refused():
    base = BaseLine(stadium())
    free, resolution, origin = track_around(base, 0.8)
    free[:, free.shape[1] // 2] = False
    with pytest.raises(RuntimeError):
        make_lanes(base, free, resolution, origin)


def test_line_offsets_ignore_other_parts_of_the_track():
    base = BaseLine(stadium(radius=1.0))
    np.testing.assert_allclose(line_offsets(base, base.points(np.full(base.n, 0.2)), *np.full((2, base.n), 0.7)),
                               0.2, atol=0.02)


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
