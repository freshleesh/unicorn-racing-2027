"""Axle forces, Pacejka fits and identifiability on synthetic data."""
import numpy as np
import pytest
import synthetic as syn
from unicorn_identification import tyres
import unicorn_identification_vd as vd


def axle(values):
    a = vd.AxleTire()
    for k, v in values.items():
        setattr(a, k, v)
    return a


def curve(values, alpha):
    return np.asarray(vd.magic_formula(axle(values), np.asarray(alpha, float)))


def test_the_magic_formula_matches_the_bindings():
    alpha = np.linspace(-1.0, 1.0, 41)
    p = syn.TRUE_FRONT
    np.testing.assert_allclose(
        tyres.magic(alpha, p['B'], p['C'], p['D'], p['E']), curve(p, alpha), atol=1e-12)


def test_axle_forces_reproduce_the_plants_forces():
    rng = np.random.default_rng(1)
    n = 400
    vx, vy = rng.uniform(2, 6, n), rng.uniform(-0.5, 0.5, n)
    r, delta = rng.uniform(-3, 3, n), rng.uniform(-0.35, 0.35, n)
    wheel, ax = vx * rng.uniform(0.97, 1.03, n), rng.uniform(-3, 3, n)
    v, t = syn.vehicle(), syn.tyres()
    f = {k: np.asarray(x) for k, x in vd.forces(v, t, vx, vy, r, delta, wheel, ax).items()}
    ay, rdot = f['fy_body'] / v.m, f['mz'] / v.Iz
    out = tyres.axle_forces(v, delta, ay, rdot, f['fx_front'])
    np.testing.assert_allclose(out['fy_front'], f['fy_front'], atol=1e-9)
    np.testing.assert_allclose(out['fy_rear'], f['fy_rear'], atol=1e-9)
    alpha_f, alpha_r = tyres.slip_angles(v, vx, vy, r, delta)
    np.testing.assert_allclose(alpha_f, -f['alpha_front'], atol=2e-3)
    np.testing.assert_allclose(alpha_r, -f['alpha_rear'], atol=1e-9)


def samples(truth, alpha_max, n=3000, noise_y=0.04, noise_a=0.008, seed=0):
    rng = np.random.default_rng(seed)
    alpha = rng.choice([-1, 1], n) * alpha_max * rng.uniform(0, 1, n) ** 1.8
    y = curve(truth, alpha) + noise_y * rng.standard_normal(n)
    return (alpha + noise_a * rng.standard_normal(n), y, np.full(n, noise_a),
            np.arange(n) * 0.04)


def curve_error(fit, truth, alpha_max):
    a = np.linspace(0, alpha_max, 200)
    return np.max(np.abs(curve(fit.values, a) - curve(truth, a)))


def test_full_mode_recovers_the_curve_through_the_peak():
    alpha, y, sa, t = samples(syn.TRUE_FRONT, 0.6)
    fit = tyres.fit_axle(alpha, y, sa, t, syn.PRIOR_FRONT, mode='full')
    assert all(fit.identified.values())
    assert curve_error(fit, syn.TRUE_FRONT, 0.6) < 0.04
    peak, at = tyres.peak(fit.values)
    true_peak, true_at = tyres.peak(syn.TRUE_FRONT)
    assert peak == pytest.approx(true_peak, rel=0.05) and abs(at - true_at) < 0.03
    low, high = fit.band(np.array([0.1]))
    assert low[0] < curve(fit.values, [0.1])[0] < high[0]


def test_data_below_the_peak_fixes_the_shape_to_the_prior():
    alpha, y, sa, t = samples(syn.TRUE_FRONT, 0.14)
    fit = tyres.fit_axle(alpha, y, sa, t, syn.PRIOR_FRONT, mode='full')
    assert not fit.identified['C'] and not fit.identified['E']
    assert fit.values['C'] == syn.PRIOR_FRONT['C'] and fit.values['E'] == 0.0
    assert 'C' in fit.notes


def test_data_in_the_linear_range_fixes_the_peak_too():
    alpha, y, sa, t = samples(syn.TRUE_FRONT, 0.04, noise_y=0.02, noise_a=0.003)
    fit = tyres.fit_axle(alpha, y, sa, t, syn.PRIOR_FRONT, mode='full')
    assert not fit.identified['D'] and fit.values['D'] == syn.PRIOR_FRONT['D']
    assert fit.identified['B']
    k = fit.values
    true_k = syn.TRUE_FRONT['B'] * syn.TRUE_FRONT['C'] * syn.TRUE_FRONT['D']
    assert k['B'] * k['C'] * k['D'] == pytest.approx(true_k, rel=0.12)


def test_track_mode_scales_stiffness_and_peak_only():
    prior = syn.TRUE_FRONT
    truth = {**prior, 'D': prior['D'] * 0.85, 'B': prior['B'] * 1.2 / 0.85}
    alpha, y, sa, t = samples(truth, 0.25)
    fit = tyres.fit_axle(alpha, y, sa, t, prior, mode='track')
    assert fit.values['C'] == prior['C'] and fit.values['E'] == prior['E']
    assert fit.scales['peak'] == pytest.approx(0.85, rel=0.05)
    assert fit.scales['stiffness'] == pytest.approx(1.2, rel=0.05)


def test_outliers_do_not_move_the_curve():
    alpha, y, sa, t = samples(syn.TRUE_REAR, 0.5)
    y[::40] += 1.5
    fit = tyres.fit_axle(alpha, y, sa, t, syn.PRIOR_REAR, mode='full')
    assert curve_error(fit, syn.TRUE_REAR, 0.5) < 0.05


def test_too_few_samples_keep_the_prior():
    fit = tyres.fit_axle(np.zeros(5), np.zeros(5), np.zeros(5), np.arange(5.0),
                         syn.PRIOR_FRONT, mode='full')
    assert not any(fit.identified.values()) and fit.values == syn.PRIOR_FRONT


def test_from_a_synthetic_run_both_axles_are_recovered():
    specs = [{'name': 'ramp_steer_left', 'type': 'ramp_steer', 'speed': 2.5, 'angle': 0.38,
              'duration': 8.0},
             {'name': 'ramp_steer_right', 'type': 'ramp_steer', 'speed': 3.5,
              'angle': -0.3, 'duration': 8.0},
             {'name': 'slalom', 'type': 'slalom', 'speed': 3.0, 'amplitude': 0.25,
              'frequency': 0.8, 'duration': 8.0},
             {'name': 'beyond_peak', 'type': 'beyond_peak', 'speed': 4.5, 'boost_speed': 6.5,
              'angle': 0.41, 'period': 1.6, 'duration': 9.6}]
    run = syn.run(specs, noise=0.5)
    result = tyres.fit_tyres([run], syn.vehicle(), syn.prior_tyres(), syn.TRUE_SERVO,
                             (syn.S_MIN, syn.S_MAX), mode='full', kx=20.0)
    for name, truth in (('front', syn.TRUE_FRONT), ('rear', syn.TRUE_REAR)):
        fit = result.axles[name]
        assert curve_error(fit, truth, min(fit.alpha_range, 0.6)) < 0.06, (name, fit.values)


def test_combined_slip_samples_are_fitted_through_the_plants_friction_circle():
    rng = np.random.default_rng(5)
    alpha, _, sa, t = samples(syn.TRUE_FRONT, 0.6, noise_y=0.0, noise_a=0.0)
    x0 = np.where(np.abs(alpha) > 0.15, rng.uniform(0.3, 1.05, len(alpha)), 0.0)
    tan_steer = np.where(x0 > 0, np.tan(np.clip(alpha, -0.4, 0.4)), 0.0)
    f = curve(syn.TRUE_FRONT, alpha)
    k = np.minimum(1.0, 1.05 / np.maximum(np.hypot(x0, f), 1e-9))
    y = k * (f + x0 * tan_steer) + 0.03 * rng.standard_normal(len(alpha))
    fit = tyres.fit_axle(alpha, y, sa, t, syn.PRIOR_FRONT, mode='full', x0=x0,
                         tan_steer=tan_steer, mu=1.05)
    assert curve_error(fit, syn.TRUE_FRONT, 0.6) < 0.04
    shown = tyres.lateral_equivalent(fit.values, alpha, y, x0, tan_steer, 1.05)
    assert np.sqrt(np.mean((shown - f) ** 2)) < 0.07


def test_longitudinal_stiffness_is_not_attenuated_by_slip_noise():
    run = syn.run([syn.speed_steps()], noise=1.0)
    # the estimator's speed error is correlated in time, so filtering keeps it
    rng, error = np.random.default_rng(11), 0.0
    for i in range(len(run.signals['t'])):
        error += -0.01 / 0.2 * error + 0.025 * np.sqrt(2 * 0.01 / 0.2) * rng.standard_normal()
        run.signals['vx'][i] += error
    fit = tyres.fit_kx([run], syn.vehicle(), syn.prior_tyres(), syn.TRUE_SERVO,
                       (syn.S_MIN, syn.S_MAX), {'rolling_accel': 0.0, 'drag': 0.0})
    assert fit.identified['kx'], fit.notes
    assert fit.values['kx'] == pytest.approx(20.0, rel=0.15)
