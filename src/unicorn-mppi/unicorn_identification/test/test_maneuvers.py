"""Maneuver generators: the commands each kind produces, and when it ends."""
import math

import pytest

from unicorn_identification import maneuvers as mv

L = 0.33


def state(x=0.0, y=0.0, yaw=0.0, vx=0.0, r=0.0):
    return {'x': x, 'y': y, 'yaw': yaw, 'vx': vx, 'r': r}


def make(kind, **kw):
    return mv.make_segment({'name': 's', 'type': kind, **kw}, wheelbase=L)


def test_hold_keeps_the_speed_with_the_wheels_straight():
    s = make('hold', speed=1.5, duration=2.0)
    assert s.command(0.5, state()) == mv.Command(1.5, 0.0)
    assert not s.done(1.99, state()) and s.done(2.0, state())


def test_steer_steps_lead_in_then_each_amplitude_in_turn():
    s = make('steer_steps', speed=1.0, amplitudes=[0.1, -0.2, 0.0], step_duration=1.0,
             lead_in=2.0)
    assert s.command(1.0, state()) == mv.Command(1.0, 0.0)
    assert s.command(2.5, state()).steer == 0.1
    assert s.command(3.5, state()).steer == -0.2
    assert s.command(4.5, state()).steer == 0.0
    assert not s.done(4.9, state()) and s.done(5.0, state())


def test_speed_steps_are_straight():
    s = make('speed_steps', levels=[1.0, 3.0, 0.0], step_duration=2.0)
    assert s.command(2.5, state()) == mv.Command(3.0, 0.0)
    assert s.done(6.0, state())


def test_ramp_steer_goes_linearly_to_the_angle_and_holds_the_speed():
    s = make('ramp_steer', speed=2.5, angle=-0.3, duration=6.0, lead_in=1.0)
    assert s.command(0.5, state()).steer == 0.0
    assert s.command(4.0, state()).steer == pytest.approx(-0.15)
    assert s.command(7.0, state()) == mv.Command(2.5, -0.3)


def test_circle_accel_steers_for_the_radius_and_corrects_with_the_yaw_rate():
    s = make('circle_accel', radius=2.0, speed_from=1.0, speed_to=3.0, duration=4.0,
             gain=0.1, lead_in=0.0)
    on_circle = state(vx=2.0, r=1.0)           # exactly v / R
    c = s.command(2.0, on_circle)
    assert c.speed == pytest.approx(2.0)
    assert c.steer == pytest.approx(math.atan(L / 2.0))
    assert s.command(2.0, state(vx=2.0, r=0.5)).steer > c.steer
    right = make('circle_accel', radius=-2.0, speed_from=1.0, speed_to=1.0, duration=1.0,
                 gain=0.1, lead_in=0.0)
    assert right.command(0.5, state(vx=1.0, r=-0.5)).steer == pytest.approx(-math.atan(L / 2.0))


def test_slalom_is_a_sine_after_the_lead_in():
    s = make('slalom', speed=3.0, amplitude=0.2, frequency=0.5, duration=4.0, lead_in=1.0)
    assert s.command(1.5, state()).steer == pytest.approx(0.2)
    assert s.command(2.5, state()).steer == pytest.approx(-0.2)


def test_beyond_peak_flicks_the_steering_and_pulses_the_throttle():
    s = make('beyond_peak', speed=4.0, boost_speed=6.0, angle=0.4, period=1.0, duration=4.0,
             lead_in=1.0)
    first, second = s.command(1.25, state()), s.command(1.75, state())
    assert (first.steer, second.steer) == (0.4, -0.4)
    assert {first.speed, second.speed} == {4.0, 6.0}


def test_coast_accelerates_then_releases_the_motor():
    s = make('coast', speed=4.0, accel_duration=3.0, duration=2.0)
    assert not s.command(1.0, state()).coast
    assert s.command(3.5, state()).coast and s.done(5.0, state())


def test_goto_drives_towards_the_point_and_ends_near_it():
    s = make('goto', x=0.0, y=0.0, speed=1.5, tolerance=1.0, timeout=30.0)
    ahead_left = s.command(0.0, state(x=-5.0, y=-2.0, yaw=0.0))
    assert ahead_left.steer > 0.0 and ahead_left.speed == 1.5
    behind = s.command(0.0, state(x=5.0, y=0.5, yaw=0.0))
    assert abs(behind.steer) == pytest.approx(mv.GOTO_MAX_STEER)
    assert not s.done(1.0, state(x=2.0))
    assert s.done(1.0, state(x=0.5, y=0.3))
    assert s.done(30.0, state(x=50.0))


def test_the_sequence_skips_what_the_mode_does_not_allow():
    config = {'sequence': [{'name': 'a', 'type': 'hold', 'speed': 0, 'duration': 1},
                           {'name': 'b', 'type': 'beyond_peak', 'speed': 4, 'boost_speed': 5,
                            'angle': 0.4, 'period': 1, 'duration': 2, 'car': False},
                           {'name': 'c', 'type': 'coast', 'speed': 3, 'accel_duration': 2,
                            'duration': 2}],
              'car': {'enable': []}}
    assert [s.name for s in mv.build_sequence(config, 'sim', L, coast=True)] == ['a', 'b', 'c']
    assert [s.name for s in mv.build_sequence(config, 'car', L, coast=False)] == ['a']
    config['car']['enable'] = ['b']
    config['car']['per_maneuver'] = {'a': {'speed_max': 0.5}}
    car = mv.build_sequence(config, 'car', L, coast=False)
    assert [s.name for s in car] == ['a', 'b'] and car[0].limits == {'speed_max': 0.5}
    assert mv.build_sequence(config, 'sim', L, coast=True)[0].limits == {}


def test_an_unknown_type_or_key_is_an_error():
    with pytest.raises(ValueError):
        make('jump', height=1.0)
    with pytest.raises(ValueError):
        make('hold', speed=1.0, duration=1.0, sped=2.0)


def test_goto_slows_down_straight_before_it_turns():
    # in the smoke run, steering hard while braking from a 5.5 m/s circle spun the car
    s = make('goto', x=0.0, y=0.0, speed=2.0)
    fast = s.command(0.0, state(x=-5.0, y=-3.0, vx=5.0))
    assert fast == mv.Command(2.0, 0.0)
    assert s.command(0.0, state(x=-5.0, y=-3.0, vx=2.3)).steer > 0.0


def test_goto_is_not_over_while_the_car_is_still_fast_at_the_point():
    # otherwise the next maneuver starts in the middle of the last one's slide
    s = make('goto', x=0.0, y=0.0, speed=2.0)
    assert not s.done(1.0, state(x=0.3, vx=5.4, r=2.0))
    assert not s.done(1.0, state(x=0.3, vx=2.0, r=2.0))
    assert s.done(1.0, state(x=0.3, vx=2.0, r=0.2))
