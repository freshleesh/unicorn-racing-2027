import numpy as np
import pytest
from synthetic import lanes

from unicorn_lane_changer.geometry import curvature
from unicorn_lane_changer.lane_keyboard import request_of
from unicorn_lane_changer.state_machine import LaneStateMachine
from unicorn_lane_changer.transition import plan_change, plan_recovery, Reference, TransitionConfig


def drive(machine, metres, step=0.1, offset=0.0):
    """A car that stays `offset` beside the reference; returns the states in order of appearance."""
    seen = [machine.state]
    for _ in range(int(round(metres / step))):
        s = (machine.s + step) % machine.lanes.base.length
        machine.update(s, machine.lanes.base.at(machine.reference.d, s) + offset)
        if machine.state != seen[-1]:
            seen.append(machine.state)
    return seen


@pytest.fixture
def machine():
    m = LaneStateMachine(lanes())
    m.update(1.0, 0.0)
    return m


def test_lane_change_and_recovery(machine):
    assert machine.state == 'GB_TRACK' and machine.current_lane == 3
    assert machine.request(1)[0]
    assert drive(machine, 9.0) == ['TRANSITION', 'LANE_1']
    assert machine.current_lane == 1
    np.testing.assert_allclose(machine.reference.d, machine.lanes.d[1])
    assert drive(machine, 2 * machine.lanes.base.length) == ['LANE_1']
    assert machine.request(0)[0]
    assert drive(machine, 9.0) == ['RECOVERY', 'GB_TRACK']


def test_new_request_during_a_transition(machine):
    machine.request(1)
    drive(machine, 1.0)
    before = machine.reference
    assert machine.request(5)[0]
    base, s = machine.lanes.base, machine.s
    for ds in (-0.5, 0.0):
        assert abs(base.at(machine.reference.d, s + ds) - base.at(before.d, s + ds)) < 0.02
    assert drive(machine, 9.0) == ['TRANSITION', 'LANE_5']


def test_recovery_can_be_interrupted(machine):
    machine.request(2)
    drive(machine, 9.0)
    machine.request(0)
    drive(machine, 0.5)
    assert machine.state == 'RECOVERY'
    machine.request(4)
    assert drive(machine, 9.0) == ['TRANSITION', 'LANE_4']


def test_not_arrived_while_the_car_is_off_the_line(machine):
    machine.request(2)
    drive(machine, 9.0, offset=0.3)
    assert machine.state == 'TRANSITION'
    assert drive(machine, 0.5) == ['TRANSITION', 'LANE_2']


def test_refused_requests(machine):
    for line in (-1, 6, 0):
        assert not machine.request(line)[0]
    assert machine.state == 'GB_TRACK'
    assert not LaneStateMachine(lanes()).request(1)[0]


@pytest.mark.parametrize('start', [0.0, 6.0, 9.0, 12.0, 20.0])
@pytest.mark.parametrize('source, target', [(0, 1), (1, 5), (5, 1), (5, 0)])
def test_transition_is_smooth_and_inside_the_corridor(start, source, target):
    track = lanes()
    car = track.base.at(track.d[source], start)
    new = make(track, source, target, start, car)
    ahead = track.base.ahead(start)
    assert (new.d <= track.upper + 1e-9).all() and (new.d >= track.lower - 1e-9).all()
    assert abs(track.base.at(new.d, start) - car) < 0.02
    np.testing.assert_allclose(new.d[(ahead > new.length) & (ahead < track.base.length - 5.0)],
                               track.d[target][0], atol=1e-9)
    kappa = curvature(track.base.points(new.d))[ahead < new.length]
    assert np.abs(kappa).max() <= 1.0
    v = new.v[ahead < new.length]
    assert (v ** 2 * np.abs(kappa) <= 4.0 + 1e-6).all()


@pytest.mark.parametrize('offset', [-0.1, 0.1])
@pytest.mark.parametrize('source, target', [(1, 5), (5, 1), (5, 0)])
def test_transition_has_no_kink_when_the_car_is_off_its_line(offset, source, target):
    track = lanes()
    for start in np.arange(0.0, track.base.length, 2.0):
        car = track.base.at(track.d[source], start) + offset
        new = make(track, source, target, start, car)
        assert abs(track.base.at(new.d, start) - car) < 0.02
        kappa = curvature(track.base.points(new.d))[track.base.ahead(start) < new.length]
        assert np.abs(kappa).max() <= 0.9 * 1.15


def make(track, source, target, start, car, speed=0.0, scale=1.0):
    old = Reference(track.d[source], track.v[source])
    if target == 0:
        return plan_recovery(track, old, target, start, car, speed, TransitionConfig(), scale)
    return plan_change(track, old, target, start, car, speed, TransitionConfig(), scale)


def test_a_lane_change_is_short_and_a_recovery_long():
    track, config = lanes(), TransitionConfig()
    assert make(track, 0, 1, 2.0, 0.0).length == config.length
    assert make(track, 1, 0, 2.0, track.base.at(track.d[1], 2.0)).length >= config.recovery_min_length


def test_a_fast_car_brakes_on_its_line_before_the_turn():
    track = lanes()
    slow, fast = (make(track, 1, 5, 2.0, track.base.at(track.d[1], 2.0), v) for v in (1.0, 3.0))
    lead = TransitionConfig().lead_time
    assert slow.braking == 1.0 * lead and fast.braking > 3.0 * lead + 0.2
    assert track.base.at(fast.v, 2.0) >= 3.0 - 0.2
    straight = track.base.ahead(2.0) < fast.braking
    np.testing.assert_allclose(fast.d[straight], track.d[1][straight], atol=1e-6)


@pytest.mark.parametrize('scale', [0.5, 1.0])
@pytest.mark.parametrize('target', [0, 5])
def test_no_braking_in_the_turn(target, scale):
    track = lanes()
    new = make(track, 1, target, 2.0, track.base.at(track.d[1], 2.0), 3.0 * scale, scale)
    ahead = track.base.ahead(2.0)
    order = np.argsort(ahead)
    turn = order[(ahead[order] >= new.braking) & (ahead[order] <= new.braking + 0.6 * (new.length - new.braking))]
    assert (np.diff(new.v[turn]) >= -1e-6).all()


def test_keys():
    assert [request_of(k) for k in '15rRx0'] == [1, 5, 0, 0, None, None]
