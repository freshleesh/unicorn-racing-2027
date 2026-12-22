import math

import numpy as np
import pytest
from synthetic import lanes

from unicorn_lane_changer.geometry import curvature
from unicorn_lane_changer.avoidance import (BRAKE, GENTLE, SLOW, STOP, SWERVE, AvoidanceConfig, ObstacleMemory, Planner,
                                            _Window, first_below)
from unicorn_lane_changer.state_machine import GB_TRACK, RECOVERY, LaneStateMachine
from unicorn_lane_changer.transition import S_CURVES, Reference, TransitionConfig

RADIUS = 0.15
ALL = [1, 2, 3, 4, 5]


def setup(speed=6.0, half_width=0.8):
    tracks = lanes(half_width, speed)
    return tracks, Planner(tracks, AvoidanceConfig(), TransitionConfig(steering_use=0.95))


def at_gap(gap, d=0.0, s=0.5):
    """An obstacle this far in front of the bumper of a car at s."""
    return s + 0.455 + RADIUS + gap, d, RADIUS


def plan(planner, tracks, obstacles, speed, targets=ALL):
    return planner.plan(obstacles, Reference(tracks.d[0], tracks.v[0]), targets, 0.5, 0.0, speed)


def outline_gap(planner, tracks, line, obstacles):
    window = _Window(tracks, line, 0.5, 0.0, planner.config, planner.transition)
    return window.present(line.d).clearance(obstacles).min()


@pytest.mark.parametrize('speed, gap, stage', [
    (3.0, 5.0, GENTLE), (2.0, 1.2, BRAKE), (4.0, 1.9, SWERVE), (2.0, 0.5, STOP), (1.0, 0.5, STOP)])
def test_the_first_possible_stage_is_used(speed, gap, stage):
    tracks, planner = setup()
    found = plan(planner, tracks, [at_gap(gap)], speed)
    assert found.stage == stage
    if stage != STOP:
        assert outline_gap(planner, tracks, found.reference, [at_gap(gap)]) > 0.03


@pytest.mark.parametrize('speed, gap', [(1.0, 0.9), (2.0, 1.1), (3.0, 1.6), (4.0, 2.3)])
def test_smallest_gaps_of_the_goals(speed, gap):
    tracks, planner = setup()
    assert plan(planner, tracks, [at_gap(gap)], speed).stage != STOP


def test_a_swerve_neither_brakes_nor_asks_for_more_than_the_steering_and_the_tyres_have():
    tracks, planner = setup()
    found = plan(planner, tracks, [at_gap(1.9)], 4.0)
    line = found.reference
    passed = 4.0                # [m] until the obstacle is behind; the bend after it is slower
    turn = tracks.base.ahead(0.5) <= passed
    assert np.ptp(line.v[turn]) < 0.2 and line.v[turn].max() <= 4.0 + 1e-6
    window = _Window(tracks, line, 0.5, 0.0, planner.config, planner.transition)
    path = window.present(line.d)
    kappa = path.kappa[0, path.a <= passed].max()
    assert kappa <= planner.transition.sharp_kappa and 16.0 * kappa <= tracks.limits['a_y']


def test_the_lane_with_the_least_sideways_movement_wins_and_must_stay_free():
    tracks, planner = setup()
    near = plan(planner, tracks, [at_gap(4.0, d=0.1)], 2.0)
    assert near.target == 4
    # lane 4 is blocked farther on, lane 2 is not
    far = plan(planner, tracks, [at_gap(4.0, d=0.1), (6.9, -0.4, RADIUS)], 2.0)
    assert far.target != 4 and far.stage == GENTLE


def test_stop_keeps_its_distance():
    tracks, planner = setup()
    wall = [at_gap(4.0, d) for d in (-0.8, -0.4, 0.0, 0.4, 0.8)]
    found = plan(planner, tracks, wall, 3.0)
    assert found.stage == STOP
    ahead = tracks.base.ahead(0.5)
    rest = ahead[found.reference.v <= 0.0].min()
    assert 0.2 <= 4.0 - rest <= 0.6
    assert found.reference.v[ahead < 0.2].min() > 2.5


def test_s_curves_are_steps_that_start_harder_with_an_early_split():
    u = np.linspace(0.0, 1.0, 101)
    even, early = (shape(u) for shape in S_CURVES)
    for f in (even, early):
        assert f[0] == 0.0 and f[-1] == pytest.approx(1.0) and (np.diff(f) >= 0.0).all()
    bend = lambda f: np.diff(f, 2) * 1e4  # noqa: E731
    assert bend(even).max() == pytest.approx(-bend(even).min(), rel=0.02) and bend(even).max() < 5.1
    assert bend(early).max() > 1.8 * -bend(early).min()


def machine(half_width=0.8):
    m = LaneStateMachine(lanes(half_width))
    m.update(0.0, 0.0)
    return m


def drive(m, obstacles, distance, speed=2.0, step=0.05):
    """An ideal car on the reference; returns the smallest outline gap and the states seen."""
    gap, states, s = math.inf, [], m.s
    for _ in range(int(distance / step)):
        ahead = m.lanes.base.at(m.reference.v, s)
        s += step if ahead > 0.05 else 0.0
        m.update(s % m.lanes.base.length, m.lanes.base.at(m.reference.d, s))
        m.set_obstacles(obstacles)
        m.avoid(speed if ahead > 0.05 else 0.0)
        window = _Window(m.lanes, m.reference, m.s, m.d, m.planner.config, m.config)
        gap = min(gap, window.present(m.reference.d).clearance(obstacles)[0, 0]) if obstacles else gap
        if not states or states[-1] != m.state:
            states.append(m.state)
    return gap, states


def test_around_the_obstacle_and_back_to_the_raceline():
    m = machine()
    gap, states = drive(m, [(5.0, 0.0, RADIUS)], 18.0)
    assert gap > 0.05
    assert states == ['TRANSITION', RECOVERY, GB_TRACK]


def test_a_line_chosen_by_hand_is_left_for_an_obstacle_and_taken_again():
    m = machine()
    assert m.request(4, 2.0)[0]
    gap, states = drive(m, [(6.0, -0.4, RADIUS)], 16.0)
    assert gap > 0.05 and states[-1] == 'LANE_4' and m.revision > 4


def test_a_blocked_line_is_refused():
    m = machine()
    m.set_obstacles([(4.0, -0.4, RADIUS)])
    accepted, reason = m.request(4, 1.0)
    assert not accepted and 'obstacle' in reason and m.state == GB_TRACK
    assert m.request(1, 1.0)[0]


def test_stop_and_go_on_when_the_obstacle_is_gone():
    m = machine(half_width=0.1)
    _, states = drive(m, [(5.0, 0.0, RADIUS)], 8.0)
    assert states[-1] == STOP and 0.2 <= 5.0 - RADIUS - 0.455 - m.s <= 0.6
    m.set_obstacles([])
    m.avoid(0.0)
    assert m.state == GB_TRACK and m.reference.v.min() > 0.0


def test_nothing_happens_without_an_obstacle_or_for_one_beside_the_track():
    m = machine()
    before = m.revision
    drive(m, [], 5.0)
    drive(m, [(9.0, 1.2, RADIUS)], 5.0)
    assert m.revision == before


def test_memory_needs_several_sightings_and_forgets():
    memory, car = ObstacleMemory(confirm=3, forget=1.0), (0.0, 0.0, 0.0)
    for k in range(3):
        assert memory.obstacles(0.1 * k, car) == []
        memory.update([(3.0, 0.0)], 0.1 * k, car)
    assert memory.obstacles(0.2, car) == [(3.0, 0.0, 0.15)]
    assert memory.obstacles(1.5, car) == []


def test_memory_drops_a_flicker_and_keeps_what_is_beside_the_car():
    memory = ObstacleMemory(confirm=2, forget=0.5)
    memory.update([(3.0, 0.0)], 0.0, (0.0, 0.0, 0.0))
    memory.update([], 0.1, (0.0, 0.0, 0.0))
    memory.update([(3.0, 0.0)], 0.2, (0.0, 0.0, 0.0))
    assert memory.obstacles(0.2, (0.0, 0.0, 0.0)) == []
    memory.update([(3.0, 0.0)], 0.3, (0.0, 0.0, 0.0))
    assert len(memory.obstacles(5.0, (3.0, 0.4, 0.0))) == 1
    assert memory.obstacles(5.0, (6.0, 0.4, 0.0)) == []


def test_memory_moves_the_seen_surface_to_the_centre():
    memory = ObstacleMemory(confirm=1, surface_offset=0.12)
    memory.update([(2.0, 0.0)], 0.0, (0.0, 0.0, 0.0))
    assert memory.obstacles(0.0, (0.0, 0.0, 0.0))[0][0] == pytest.approx(2.12)


def test_memory_keeps_the_radius_that_came_with_an_obstacle():
    memory = ObstacleMemory(confirm=1)
    memory.update([(2.0, 0.0, 0.3), (4.0, 0.0)], 0.0, (0.0, 0.0, 0.0))
    assert [k[2] for k in memory.obstacles(0.0, (0.0, 0.0, 0.0))] == [0.3, 0.15]


def test_first_below():
    assert first_below(np.array([[3.0, 0.1], [3.0, 3.0]]), np.array([1.0, 2.0]), 0.2).tolist() == [2.0, math.inf]


def test_more_steering_use_passes_an_obstacle_that_is_closer_at_low_speed():
    tracks, planner = setup()
    assert plan(planner, tracks, [at_gap(0.5)], 1.0).stage == 'STOP'
    planner.transition.steering_use = 1.2
    assert plan(planner, tracks, [at_gap(0.5)], 1.0).stage in ('BRAKE', 'SWERVE')
    # at speed the tyres are the limit, not the steering: no turn is left, so it brakes
    assert plan(planner, tracks, [at_gap(1.0)], 4.0).stage == SLOW


def test_too_late_to_stop_it_turns_although_the_room_is_too_small():
    tracks, planner = setup()
    late = plan(planner, tracks, [at_gap(1.5)], 4.0)
    assert late.stage == SWERVE and late.gap < planner.config.margin


def test_without_a_lane_change_a_fast_car_slows_down_and_does_not_stop():
    tracks, planner = setup()
    planner.config.horizon = 8.0
    planner.transition.grip_share = 0.3     # no planned change is allowed at this speed
    planner.config.gentle_grip = planner.config.swerve_grip = 0.1
    found = plan(planner, tracks, [at_gap(6.0)], 4.5)
    assert found.stage == SLOW
    ahead = tracks.base.ahead(0.5)
    assert found.reference.v[ahead < 6.0].min() == pytest.approx(planner.config.slow_speed, abs=0.05)
    # at the last moment it turns, without braking in the turn
    found = plan(planner, tracks, [at_gap(1.9)], 4.5)
    assert found.stage == SWERVE and found.reference.v[ahead < 1.8].min() > 4.3


def test_the_last_way_out_is_kept_although_it_is_narrow():
    m = machine()
    m.planner.config.gentle_grip = m.planner.config.swerve_grip = m.config.grip_share = 0.1
    obstacle = [(0.455 + RADIUS + 1.5, 0.0, RADIUS)]
    m.set_obstacles(obstacle)
    m.avoid(4.0)
    assert m.maneuver == SWERVE
    revision = m.revision
    m.update(0.24, m.lanes.base.at(m.reference.d, 0.24))
    m.set_obstacles(obstacle)
    m.avoid(4.0)
    assert m.revision == revision


def test_a_track_that_is_blocked_everywhere_means_stop_from_afar():
    tracks, planner = setup()
    planner.config.horizon = 8.0
    wall = [at_gap(6.0, d) for d in np.arange(-1.2, 1.21, 0.2)]
    assert plan(planner, tracks, wall, 4.5).stage == STOP


def test_the_last_way_out_does_not_ask_for_more_than_the_tyres_have():
    tracks, planner = setup()
    for gap in (1.0, 1.5, 1.9):
        found = plan(planner, tracks, [at_gap(gap)], 4.0)
        if found.stage == SWERVE:
            line = np.abs(curvature(tracks.base.points(found.reference.d)))
            turn = tracks.base.ahead(0.5) < found.reference.length
            assert line[turn].max() * 4.0 ** 2 <= 1.25 * planner.config.last_grip * tracks.limits['a_y']
