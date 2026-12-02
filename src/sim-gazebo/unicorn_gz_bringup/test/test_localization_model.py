"""The stand-in localisation: rate, delay and the injected faults."""
import json
import math
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'scripts'))
from localization_model import Faults, Model, parse_events, preset   # noqa: E402


def feed(model, seconds, rate_in=80.0, start_moving=1.0):
    """Truth at rate_in along x at 2 m/s from t = start_moving; returns outputs."""
    out = []
    for i in range(int(seconds * rate_in)):
        t = i / rate_in
        x = max(0.0, t - start_moving) * 2.0
        r = model.sample(t, x, 0.0, 0.0, speed=2.0 if t >= start_moving else 0.0)
        if r:
            out.append(r)
    return out


def test_decimates_to_the_configured_rate_and_keeps_the_true_stamp():
    out = feed(Model(rate=10.0, noise_xy=0.0, noise_yaw=0.0), 5.0)
    stamps = np.array([r.stamp for r in out])
    assert 48 <= len(out) <= 51
    np.testing.assert_allclose(np.diff(stamps), 0.1, atol=0.013)
    for r in out:
        assert math.isclose(r.x, max(0.0, r.stamp - 1.0) * 2.0, abs_tol=1e-9)


def test_publishes_later_than_the_stamp_like_the_measured_localisation():
    out = feed(Model(rate=10.0, delay_base=0.012, delay_exp=0.004, delay_max=0.06, seed=3), 60.0)
    d = np.array([r.publish_at - r.stamp for r in out])
    assert d.min() >= 0.012 and d.max() <= 0.060 + 1e-9
    assert 0.013 < np.median(d) < 0.017 and 0.020 < np.percentile(d, 95) < 0.028


def test_a_dropout_is_timed_from_the_first_motion():
    out = feed(Model(rate=10.0, noise_xy=0.0, faults=Faults(dropouts=[(2.0, 0.5)])), 6.0)
    stamps = [r.stamp for r in out]
    assert not [s for s in stamps if 3.02 < s < 3.48]
    assert [s for s in stamps if 2.8 < s < 3.0] and [s for s in stamps if 3.5 < s < 3.7]


def test_a_jump_shifts_every_later_pose():
    out = feed(Model(rate=10.0, noise_xy=0.0, faults=Faults(jumps=[(2.0, 0.5, -0.2)])), 6.0)
    for r in out:
        shift = r.x - max(0.0, r.stamp - 1.0) * 2.0
        if r.stamp < 2.99:
            assert abs(shift) < 1e-9 and r.y == 0.0
        elif r.stamp > 3.01:
            assert math.isclose(shift, 0.5, abs_tol=1e-9) and math.isclose(r.y, -0.2)


def test_event_strings():
    assert parse_events('', 2) == []
    assert parse_events('20:0.5, 40:0.5', 2) == [(20.0, 0.5), (40.0, 0.5)]
    assert parse_events('30:0.5:0', 3) == [(30.0, 0.5, 0.0)]


def test_rate_zero_passes_every_sample_through():
    out = feed(Model(rate=0.0, noise_xy=0.0, noise_yaw=0.0, delay_base=0.0, delay_exp=0.0), 2.0)
    assert len(out) == 160


GOLDEN = os.path.join(os.path.dirname(__file__), 'data_none_s1.json')


def test_preset_none_is_bit_identical_to_the_s1_model():
    model = Model(seed=3, faults=Faults(dropouts=[(2.0, 0.5)], jumps=[(3.0, 0.5, 0.0)]),
                  **preset('none'))
    out = []
    for i in range(int(5.0 * 80)):
        t = i / 80
        x = max(0.0, t - 1.0) * 2.0
        r = model.sample(t, x, 0.3 * x, 0.2, speed=2.0 if t >= 1.0 else 0.0)
        if r:
            out.append([r.stamp, r.publish_at, r.x, r.y, r.yaw])
    with open(GOLDEN) as f:
        assert out == json.load(f)


def bias_series(seconds=4000.0, **kw):
    model = Model(rate=10.0, noise_xy=0.0, noise_yaw=0.0, delay_base=0.0, delay_exp=0.0, **kw)
    out = [model.sample(i * 0.1, 0.0, 0.0, 0.0, speed=2.0) for i in range(int(seconds * 10))]
    a = np.array([[r.x, r.y, r.yaw] for r in out if r])
    return a[:, 0], a[:, 1], a[:, 2]


def test_each_bias_has_its_size_and_time_constant():
    long, lat, yaw = bias_series(bias_long=0.03, bias_lat=0.05, bias_yaw=0.01, bias_tau=2.0,
                                 seed=7)
    for series, sigma in ((long, 0.03), (lat, 0.05), (yaw, 0.01)):
        assert math.isclose(series.std(), sigma, rel_tol=0.08)
        assert abs(series.mean()) < 0.1 * sigma
        u = series - series.mean()
        lag = 20
        correlation = np.dot(u[:-lag], u[lag:]) / np.dot(u, u)
        assert math.isclose(correlation, math.exp(-1.0), abs_tol=0.05)
    assert abs(np.corrcoef(long, lat)[0, 1]) < 0.08


def test_the_bias_is_stationary_from_the_first_pose():
    first = [bias_series(seconds=0.1, bias_lat=0.05, seed=s)[1][0] for s in range(600)]
    assert math.isclose(np.std(first), 0.05, rel_tol=0.1)


def test_the_bias_turns_with_the_car():
    model = Model(rate=10.0, noise_xy=0.0, noise_yaw=0.0, bias_lat=0.05, seed=2)
    r = model.sample(0.0, 1.0, 2.0, math.pi / 2, speed=2.0)
    assert math.isclose(r.y, 2.0, abs_tol=1e-12)
    assert abs(r.x - 1.0) > 1e-4
    left = -(r.x - 1.0)
    other = Model(rate=10.0, noise_xy=0.0, noise_yaw=0.0, bias_lat=0.05, seed=2)
    assert math.isclose(other.sample(0.0, 0.0, 0.0, 0.0, speed=2.0).y, left, abs_tol=1e-12)


def test_the_biases_do_not_disturb_the_noise_and_delay_streams():
    plain = feed(Model(seed=5), 5.0)
    biased = feed(Model(seed=5, bias_lat=0.05), 5.0)
    assert [r.publish_at for r in plain] == [r.publish_at for r in biased]
    assert [r.x for r in plain] == [r.x for r in biased]       # heading +x: only y moves


def test_presets():
    assert preset('none') == {'bias_lat': 0.0, 'bias_long': 0.0, 'bias_yaw': 0.0,
                              'bias_tau': 2.0}
    assert preset('moderate')['bias_lat'] == 0.02 and preset('bad')['bias_lat'] == 0.07
    assert math.isclose(preset('bad')['bias_yaw'], math.radians(1.0))
    with pytest.raises(ValueError):
        preset('worse')
