"""The localisation acceptance check: errors in the vehicle frame against a reference, at the candidate's stamps."""
import math
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', '..', '..', 'unicorn-mppi',
                                'unicorn_state_estimation', 'tools'))
import localization_acceptance as la   # noqa: E402


def drive(seconds=20.0, rate=100.0, speed=3.0, turn=0.4):
    t = np.arange(0.0, seconds, 1.0 / rate)
    yaw = turn * t
    x = speed / turn * np.sin(yaw)
    y = speed / turn * (1.0 - np.cos(yaw))
    return {'t': t, 'x': x, 'y': y, 'yaw': yaw, 'speed': np.full_like(t, speed)}


def candidate(ref, left=0.0, ahead=0.0, turn=0.0, stamp_error=0.0, every=10):
    k = slice(50, len(ref['t']) - 50, every)
    t, x, y, yaw = (ref[n][k] for n in ('t', 'x', 'y', 'yaw'))
    return {'t': t + stamp_error, 'x': x + ahead * np.cos(yaw) - left * np.sin(yaw),
            'y': y + ahead * np.sin(yaw) + left * np.cos(yaw), 'yaw': yaw + turn}


def test_a_constant_offset_comes_out_in_the_vehicle_frame():
    ref = drive()
    r = la.errors(ref, candidate(ref, left=0.03, ahead=-0.01, turn=math.radians(0.5)))
    assert r['lateral_m']['rms'] == pytest.approx(0.03, abs=1e-4)
    assert r['lateral_m']['mean'] == pytest.approx(0.03, abs=1e-4)
    assert r['longitudinal_m']['mean'] == pytest.approx(-0.01, abs=1e-4)
    assert r['yaw_deg']['p95'] == pytest.approx(0.5, abs=1e-3)


def test_a_time_offset_is_found_and_reported():
    ref = drive()
    late = candidate(ref, stamp_error=0.02)
    assert la.errors(ref, late)['position_m']['rms'] > 0.05
    best = la.best_time_offset(ref, late)
    assert best == pytest.approx(-0.02, abs=0.002)
    assert la.errors(ref, late, time_offset=best)['position_m']['rms'] < 0.005


def test_only_driving_samples_inside_the_reference_count():
    ref = drive()
    ref['speed'][:1000] = 0.0
    c = candidate(ref)
    c['t'][-1] = 1e9
    r = la.errors(ref, c, min_speed=1.0)
    assert r['n'] == np.sum((c['t'] >= ref['t'][1000]) & (c['t'] <= ref['t'][-1]))


def test_verdict_uses_the_accepted_limits():
    ref = drive()
    assert la.verdict(la.errors(ref, candidate(ref, left=0.025, turn=math.radians(0.3))))[0]
    marginal = la.errors(ref, candidate(ref, left=0.035, turn=math.radians(0.9)))
    assert not la.verdict(marginal)[0] and la.verdict(marginal, la.SINGLE_AXIS)[0]
    ok, reasons = la.verdict(la.errors(ref, candidate(ref, left=0.06)))
    assert not ok and any('lateral' in x for x in reasons)
    ok, reasons = la.verdict(la.errors(ref, candidate(ref, turn=math.radians(3.0))))
    assert not ok and any('yaw' in x for x in reasons)
