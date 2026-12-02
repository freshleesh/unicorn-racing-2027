"""Actuator fits on synthetic runs with known truth."""
import numpy as np
import pytest
import synthetic as syn
from unicorn_identification import actuators


@pytest.fixture(scope='module')
def steering_run():
    return syn.run([syn.steer_steps(1.0, 'steer_steps_1ms'),
                    syn.steer_steps(2.0, 'steer_steps_2ms')])


@pytest.fixture(scope='module')
def servo(steering_run):
    # prior tyres: the cornering scales must absorb the difference
    return actuators.fit_servo([steering_run], syn.vehicle(), syn.prior_tyres(),
                               syn.PRIOR_SERVO, (syn.S_MIN, syn.S_MAX))


def test_servo_delay_lag_rate_and_mapping_are_recovered(servo):
    v = servo.values
    assert v['delay'] == pytest.approx(0.035, abs=0.005)
    assert v['tau'] == pytest.approx(0.030, rel=0.15)
    assert v['rate'] == pytest.approx(2.5, rel=0.15)
    assert v['gain'] == pytest.approx(0.95, rel=0.02)
    assert v['offset'] == pytest.approx(0.02, abs=0.005)
    assert all(servo.identified.values())
    for key, (low, high) in servo.ci.items():
        assert low <= v[key] <= high and high - low > 0


def test_a_rate_limit_that_is_never_reached_is_left_at_the_prior():
    gentle = {'name': 'steer_steps_1ms', 'type': 'steer_steps', 'speed': 1.5,
              'step_duration': 1.0, 'amplitudes': [0.03, -0.03, 0.04, -0.04, 0.02, 0.0] * 3}
    fit = actuators.fit_servo([syn.run([gentle])], syn.vehicle(), syn.tyres(),
                              syn.PRIOR_SERVO, (syn.S_MIN, syn.S_MAX))
    assert not fit.identified['rate']
    assert fit.values['rate'] == syn.PRIOR_SERVO['rate']
    assert 'rate' in fit.notes


def test_without_steering_segments_the_servo_is_not_identifiable():
    run = syn.run([syn.speed_steps()])
    fit = actuators.fit_servo([run], syn.vehicle(), syn.tyres(), syn.PRIOR_SERVO,
                              (syn.S_MIN, syn.S_MAX))
    assert not any(fit.identified.values()) and fit.values == syn.PRIOR_SERVO


def test_speed_loop_lags_and_limits_are_recovered():
    fit = actuators.fit_speed([syn.run([syn.speed_steps()])], syn.PRIOR_SPEED, 7.319)
    for key, truth in syn.TRUE_SPEED.items():
        assert fit.values[key] == pytest.approx(truth, rel=0.15), key
        assert fit.identified[key], key


def test_speed_limits_that_gentle_steps_never_reach_stay_at_the_prior():
    gentle = syn.speed_steps((2.0, 2.4, 2.0, 2.4, 2.0, 2.4, 2.0))
    fit = actuators.fit_speed([syn.run([gentle])], syn.PRIOR_SPEED, 7.319)
    assert fit.values['tau_accel'] == pytest.approx(0.30, rel=0.15)
    assert not fit.identified['accel_limit'] and not fit.identified['decel_limit']
    assert fit.values['accel_limit'] == syn.PRIOR_SPEED['accel_limit']


def coast_run(rolling, drag, top=6.0, seconds=6.0):
    from unicorn_identification import data
    t = np.arange(0.0, seconds, 0.01)
    v = np.empty_like(t)
    v[0] = top
    for i in range(1, len(t)):
        v[i] = v[i - 1] - 0.01 * (rolling + drag * v[i - 1] ** 2)
    rng = np.random.default_rng(3)
    signals = {'t': t, 'vx': v + 0.01 * rng.standard_normal(len(t)), 'r': 0 * t, 'vy': 0 * t}
    return data.Run(signals=signals, cmd_t=t[:1], cmd_steer=np.zeros(1),
                    cmd_speed=np.full(1, top), segments=[data.Segment('coast', 'coast', 0.0,
                                                                      seconds)],
                    coast=np.array([[0.0, seconds]]), name='coast')


def test_resistance_comes_from_the_coast():
    fit = actuators.fit_resistance([coast_run(0.25, 0.012)],
                                   {'rolling_accel': 0.0, 'drag': 0.0})
    total = fit.values['rolling_accel'] + fit.values['drag'] * 25.0
    assert total == pytest.approx(0.25 + 0.012 * 25.0, rel=0.1)


def test_no_coast_means_no_resistance():
    run = syn.run([syn.speed_steps()])
    fit = actuators.fit_resistance([run], {'rolling_accel': 0.1, 'drag': 0.0})
    assert not any(fit.identified.values()) and fit.values['rolling_accel'] == 0.1
