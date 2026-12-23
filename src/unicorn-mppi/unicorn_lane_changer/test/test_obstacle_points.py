import numpy as np
import pytest
from synthetic import lanes

from unicorn_lane_changer.avoidance import FREE, SLOW, AvoidanceConfig, Planner, _Window
from unicorn_lane_changer.obstacle_points import Sightings, circles, cloud_xy, widen
from unicorn_lane_changer.transition import Reference, TransitionConfig


def test_circles_cover_every_point_and_stay_small():
    points = np.random.default_rng(1).uniform(-2.0, 2.0, (800, 2))
    found = np.array(circles(points))
    distance = np.hypot(points[:, None, 0] - found[:, 0], points[:, None, 1] - found[:, 1]) - found[:, 2]
    assert distance.min(axis=1).max() < 1e-9
    assert found[:, 2].max() < 0.15 and len(found) < len(points)
    assert circles(np.empty((0, 2))) == []


def test_cloud_with_padding_and_a_broken_point():
    cloud = np.array([[1.0, 2.0, 0.0, 9.0], [np.nan, 1.0, 0.0, 9.0], [-3.0, 4.0, 0.0, 9.0]], np.float32)
    np.testing.assert_allclose(cloud_xy(cloud.tobytes(), 16, (0, 4)), [[1.0, 2.0], [-3.0, 4.0]])
    assert cloud_xy(b'', 12, (0, 4)).shape == (0, 2)


def test_a_long_object_at_the_wall_leaves_the_other_lanes_free():
    tracks = lanes(0.6, 3.0)
    planner, line = Planner(tracks, AvoidanceConfig(), TransitionConfig()), Reference(tracks.d[0], tracks.v[0])
    board = np.column_stack([np.arange(2.5, 5.5, 0.05), np.full(60, 0.85)])
    box = np.array([[4.0, y] for y in np.arange(-0.1, 0.11, 0.05)])

    def stage(obstacles):
        return planner.plan(planner.ahead(obstacles, 0.5, 0.0), line, [1, 2, 3, 4, 5], 0.5, 0.0, 2.0).stage

    assert stage([(4.0, 0.85, 1.5), (4.0, 0.0, 0.1)]) in (FREE, SLOW)
    assert stage(circles(np.vstack([board, box]))) not in (FREE, SLOW)


@pytest.mark.parametrize('s', [0.5, 6.0, 14.0])
def test_clearance_is_exact_wherever_it_matters(s):
    tracks = lanes(0.8, 3.0)
    config = AvoidanceConfig(horizon=8.0)
    window = _Window(tracks, Reference(tracks.d[0], tracks.v[0]), s, 0.0, config, TransitionConfig())
    lines = window.lines(np.arange(1, 6), np.full(5, 0.5), np.full(5, 3.0), lambda u: np.clip(u, 0.0, 1.0))
    rng = np.random.default_rng(2)
    low, high = tracks.base.xy.min(axis=0) - 1.0, tracks.base.xy.max(axis=0) + 1.0
    obstacles = [(*rng.uniform(low, high), 0.1) for _ in range(60)]
    full = np.full(lines.x.shape, np.inf)
    for ox, oy, radius in obstacles:
        rx, ry = ox - lines.x, oy - lines.y
        along, side = rx * lines.cos + ry * lines.sin, np.abs(ry * lines.cos - rx * lines.sin)
        gap = np.hypot(np.maximum(np.maximum(along - config.front, -config.rear - along), 0.0),
                       np.maximum(side - config.half_width, 0.0)) - radius
        full = np.minimum(full, gap)
    found = lines.clearance(obstacles)
    near = full < config.roomy_margin
    assert near.any()
    np.testing.assert_allclose(found[near], full[near])
    assert (found[~near] >= config.roomy_margin).all()


def test_a_small_object_gets_the_least_radius_once():
    far = lambda q: np.full(len(q), 1.0)  # noqa: E731
    front = [(1.0, y, 0.03) for y in (-0.1, 0.0, 0.1)]
    assert widen(front, 0.17, far) == [(1.0, 0.0, 0.17)]
    # two objects, each on its own
    assert len(widen(front + [(2.0, 0.0, 0.0)], 0.17, far)) == 2
    long = [(x, 0.0, 0.03) for x in np.arange(0.0, 1.0, 0.1)]
    assert sorted(widen(long, 0.17, far)) == sorted(long)
    assert widen(front, 0.0, far) == front and widen([], 0.17, far) == []


def test_points_at_a_wall_are_not_widened():
    found = [(0.05, 0.0, 0.01), (0.5, 0.0, 0.01)]
    assert widen(found, 0.17, lambda q: q[:, 0]) == [(0.05, 0.0, 0.01), (0.5, 0.0, 0.17)]


def test_an_obstacle_remembered_from_the_last_lap_waits_until_it_is_seen():
    sightings, box = Sightings(forget=13.0), (4.0, 1.0, 0.05)
    assert sightings.filter([box]) == []
    sightings.update([(4.1, 1.0, 0.2)], driven=2.0)
    assert sightings.filter([box, (6.0, 1.0, 0.05)]) == [box]
    sightings.update([], driven=10.0)       # out of sight, still the same lap
    assert sightings.filter([box]) == [box]
    sightings.update([], driven=20.0)
    assert sightings.filter([box]) == []
