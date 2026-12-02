"""The analysis on synthetic runs, its saved results, and the figures from them."""
import json
import os

import numpy as np
import pytest
import synthetic as syn
from unicorn_identification import analysis, plots

SPECS = [{'name': 'steer_steps_1ms', 'type': 'steer_steps', 'speed': 1.0,
          'step_duration': 1.0, 'amplitudes': [0.2, -0.2, 0.41, -0.41, 0.1, 0.0]},
         syn.speed_steps(),
         {'name': 'ramp_steer_left', 'type': 'ramp_steer', 'speed': 2.5, 'angle': 0.38,
          'duration': 6.0},
         {'name': 'beyond_peak', 'type': 'beyond_peak', 'speed': 4.5, 'boost_speed': 6.5,
          'angle': 0.41, 'period': 1.6, 'duration': 8.0}]


def context():
    return analysis.Context(
        vp=syn.vehicle(), tp=syn.prior_tyres(), servo=syn.PRIOR_SERVO,
        speed=syn.PRIOR_SPEED, resistance={'rolling_accel': 0.0, 'drag': 0.0},
        limits=(syn.S_MIN, syn.S_MAX), v_switch=7.319,
        truth={'servo': syn.TRUE_SERVO, 'speed': syn.TRUE_SPEED,
               'tyres': {'front': syn.TRUE_FRONT, 'rear': syn.TRUE_REAR}, 'kx': 20.0,
               'resistance': {'rolling_accel': 0.0, 'drag': 0.0}})


@pytest.fixture(scope='module')
def saved(tmp_path_factory):
    out = str(tmp_path_factory.mktemp('fit'))
    results, arrays = analysis.analyse([syn.run(SPECS, noise=0.5)], context(), n_boot=40)
    analysis.save(out, results, arrays)
    return out


def test_results_are_plain_json_with_errors_against_the_truth(saved):
    with open(os.path.join(saved, 'results.json')) as handle:
        results = json.load(handle)
    for name in ('front', 'rear'):
        metrics = results['tyres'][name]['against_truth']
        assert metrics['curve_max_error'] < metrics['prior_curve_max_error']
    assert set(results['drive_force_comparison']) == {'wheel', 'small_ax', 'none'}
    assert np.load(os.path.join(saved, 'data.npz'))['front_alpha'].size > 100


def test_the_figures_come_from_the_saved_files_alone(saved, tmp_path):
    written = plots.render(saved, show=False, out=str(tmp_path))
    names = sorted(os.path.basename(p) for p in written)
    assert names == ['1_tyres.png', '2_tyre_residuals.png', '3_servo.png', '4_speed.png',
                     '5_summary.png']
    assert all(os.path.getsize(p) > 10000 for p in written)


def test_asking_for_a_window_without_a_display_only_warns():
    show, warning = plots.window_request(True, {})
    assert not show and 'DISPLAY' in warning
    assert plots.window_request(True, {'DISPLAY': ':0'}) == (True, None)
    assert plots.window_request(False, {}) == (False, None)


def test_plot_true_without_a_display_still_writes_the_files(
        saved, tmp_path, capsys, monkeypatch):
    monkeypatch.delenv('DISPLAY', raising=False)
    monkeypatch.delenv('WAYLAND_DISPLAY', raising=False)
    written = plots.render(saved, show=True, out=str(tmp_path))
    assert len(written) == 5 and 'DISPLAY' in capsys.readouterr().out
