import math

import pytest

from closed_loop import Car, drive
from unicorn_speed_fit.estimator import EstimatorConfig, LimitEstimator

START = {'a_y': 4.0, 'a_acc': 4.5, 'a_dec': 4.5}


def push(estimator, car, commands, t):
    """Runs the car on (duration, speed, steering) and returns the time and the events."""
    events = []
    for duration, speed, steering in commands:
        for step in range(int(duration / 0.002)):
            if step % 5 == 0:
                estimator.command(t, steering, speed)
                events += estimator.update(t, car.vx, car.wheel, car.rate, car.ax, car.ay)
            car.step(0.002, speed, steering)
            t += 0.002
    return t, events


def braking(start, along, stops):
    estimator, t = LimitEstimator({**START, 'a_dec': start}, EstimatorConfig(imu_x=0.0)), 0.0
    car = Car(0.0, 0.0, 0.0, along=along)
    for _ in range(stops):
        t, _ = push(estimator, car, [(3.0, 5.0, 0.0), (1.5, 0.0, 0.0)], t)
    return estimator.limits['a_dec']


@pytest.mark.parametrize('start', [2.0, 4.5, 6.0])
def test_braking_limit_is_found_from_both_sides(start):
    # the tyres give 3.2 at their peak and 81 % of it when the wheels lock, as they do in a full stop
    assert 0.81 * 3.2 < braking(start, 3.2, 12) < 1.05 * 3.2


def test_gentle_driving_changes_nothing():
    estimator, car = LimitEstimator(START, EstimatorConfig(imu_x=0.0)), Car(0.0, 0.0, 0.0)
    _, events = push(estimator, car, [(3.0, 2.5, 0.0), (3.0, 2.5, 0.12), (1.0, 2.2, 0.0), (1.0, 1.8, 0.0)], 0.0)
    # the start from standstill is hard: only the bend and the braking count here
    assert not [e for e in events if e.axis != 'a_acc']


def test_missing_data_ends_the_manoeuvre():
    estimator, car = LimitEstimator(START, EstimatorConfig(imu_x=0.0)), Car(0.0, 0.0, 0.0)
    t, _ = push(estimator, car, [(3.0, 5.0, 0.0), (0.3, 0.0, 0.0)], 0.0)
    assert estimator.running
    assert estimator.update(t, math.nan, 0.0, 0.0, 0.0, 0.0) == [] and not estimator.running


def test_low_speed_scale_keeps_the_limits():
    assert drive(0.5, 3)[-1][3] == START


def test_profile_fits_the_car():
    off, on = drive(1.0, 8, fit=False), drive(1.0, 8)
    assert on[-1][3]['a_y'] == pytest.approx(3.7, rel=0.12)
    assert on[-1][2] < 0.6 * off[-1][2]             # 95 % lateral error
    assert on[-1][0] < off[-1][0] + 0.1             # and not paid for with lap time


def test_grip_that_changes_is_followed_down_and_up():
    laps = drive(1.0, 24, grip=lambda lap: (2.4, 2.8) if 4 <= lap < 10 else (3.2, 3.7))
    assert laps[9][3]['a_y'] == pytest.approx(2.8, rel=0.12)
    assert laps[-1][3]['a_y'] > 3.1
