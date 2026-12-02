"""The whole fit on loaded runs: actuators, then tyres; comparisons; saved results."""
import dataclasses
import json
import os

import numpy as np
from unicorn_identification import actuators, stats, tyres

DRIVE_FORCE = ('wheel', 'small_ax', 'none')
ALPHA_GRID = np.linspace(0.0, 1.0, 201)
COMPARE_RANGE = 1.0          # [rad] curve errors are over the covered range, at most this


@dataclasses.dataclass
class Context:
    vp: object
    tp: object
    servo: dict
    speed: dict
    resistance: dict
    limits: tuple
    v_switch: float
    truth: dict = None        # sim only: servo, speed, resistance, kx, tyres


def _plain(value):
    if isinstance(value, dict):
        return {k: _plain(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [_plain(v) for v in value]
    if isinstance(value, np.ndarray):
        return value.tolist()
    if isinstance(value, np.generic):
        return value.item()
    return value


def _fit_dict(fit, prior):
    return {'values': fit.values, 'prior': {k: prior[k] for k in fit.values},
            'ci': fit.ci, 'identified': fit.identified, 'notes': fit.notes,
            'rmse': None if np.isnan(fit.rmse) else fit.rmse,
            'extra': getattr(fit, 'extra', {})}


def _axle_dict(fit):
    peak_value, peak_alpha = tyres.peak(fit.values)
    return {'values': fit.values, 'prior': fit.prior, 'ci': fit.ci,
            'identified': fit.identified, 'notes': fit.notes, 'rmse': fit.rmse,
            'scales': fit.scales, 'scales_ci': fit.scales_ci, 'alpha_range': fit.alpha_range,
            'n': fit.n, 'peak': peak_value,
            'peak_alpha': None if not np.isfinite(peak_alpha) else peak_alpha,
            'stiffness': fit.values['B'] * fit.values['C'] * fit.values['D']}


def curve_metrics(values, truth, alpha_range, prior=None):
    alpha = np.linspace(0.0, min(alpha_range, COMPARE_RANGE), 400)
    peak_value, peak_alpha = tyres.peak(values)
    true_value, true_alpha = tyres.peak(truth)

    def stiffness(v):
        return v['B'] * v['C'] * v['D']

    out = {'range': float(alpha[-1]),
           'curve_max_error': float(np.max(np.abs(tyres.curve(values, alpha)
                                                  - tyres.curve(truth, alpha)))),
           'peak_error_rel': peak_value / true_value - 1.0,
           'peak_alpha_error': None if not np.isfinite(peak_alpha - true_alpha)
           else peak_alpha - true_alpha,
           'stiffness_error_rel': stiffness(values) / stiffness(truth) - 1.0}
    if prior is not None:
        out['prior_curve_max_error'] = float(
            np.max(np.abs(tyres.curve(prior, alpha) - tyres.curve(truth, alpha))))
    return out


def effective_servo(runs, truth, limits):
    """Fit the servo to the ground-truth ANGLE (sim only)."""
    pieces = [(run, m) for run, s, m in actuators._slices(runs, ('steer_steps',))
              if run.gt is not None]
    if not pieces:
        return None

    def residual(x):
        p = dict(zip(actuators.SERVO_KEYS, x))
        return np.concatenate([
            (actuators.servo_angle(run, run.signals['t'][m], p, limits)
             - np.interp(run.signals['t'][m], run.gt['t'], run.gt['steer'])) / 0.005
            for run, m in pieces])

    keys = actuators.SERVO_KEYS
    bounds = [actuators.SERVO_BOUNDS[k] for k in keys]
    solution = stats.solve(residual, [truth[k] for k in keys], [b[0] for b in bounds],
                           [b[1] for b in bounds], [b[2] for b in bounds])
    return {**dict(zip(keys, (float(v) for v in solution.x))),
            'angle_rmse': float(np.sqrt(np.mean(solution.fun ** 2)) * 0.005)}


def kinematic_inversion(runs, vp, limits, servo):
    out, arrays = [], []
    for run, segment, mask in actuators._slices(runs, ('steer_steps',)):
        t = run.signals['t'][mask]
        vx, r = run.signals['vx'][mask], run.signals['r'][mask]
        kinematic = np.arctan((vp.lf + vp.lr) * r / np.maximum(vx, 0.3))
        model = actuators.servo_angle(run, t, servo, limits)
        moving = vx > 0.5
        row = {'segment': segment.name, 'speed': float(np.median(vx[moving])),
               'rmse_vs_model': float(np.sqrt(np.mean((kinematic - model)[moving] ** 2)))}
        truth = None
        if run.gt is not None:
            truth = np.interp(t, run.gt['t'], run.gt['steer'])
            error = (kinematic - truth)[moving]
            row['rmse_vs_truth'] = float(np.sqrt(np.mean(error ** 2)))
            row['model_rmse_vs_truth'] = float(
                np.sqrt(np.mean((model - truth)[moving] ** 2)))
        out.append(row)
        arrays.append({'segment': segment.name, 't': t, 'kinematic': kinematic,
                       'model': model, 'truth': truth,
                       'command': actuators.command_at(run, run.cmd_steer, t)})
    return out, arrays


def analyse(runs, context, mode='full', drive_force='wheel', servo_from=None, n_boot=300,
            compare=True, extra_delay=0.0, log=print):
    c = context
    arrays = {}
    if servo_from is None:
        log('fitting the servo (steering steps)')
        servo = actuators.fit_servo(runs, c.vp, c.tp, c.servo, c.limits, n_boot=n_boot)
        log('fitting the speed loop (speed steps) and the resistance (coasts)')
        speed = actuators.fit_speed(runs, c.speed, c.v_switch, n_boot=n_boot)
        resistance = actuators.fit_resistance(runs, c.resistance, n_boot=n_boot)
        servo_d = _fit_dict(servo, c.servo)
        speed_d, resistance_d = _fit_dict(speed, c.speed), _fit_dict(resistance, c.resistance)
    else:
        log('actuators taken from an earlier fit')
        servo_d, speed_d, resistance_d = (dict(servo_from[k]) for k in (
            'servo', 'speed', 'resistance'))
        servo_d['values'] = {**servo_d['values'],
                             'delay': servo_d['values']['delay'] + extra_delay}
    servo_values = servo_d['values']
    log('fitting the longitudinal stiffness (straight driving)')
    if mode == 'track':
        before = (servo_from or {}).get('kx', {})
        known = before.get('identified', {}).get('kx')
        kx = actuators.Fit(
            values={'kx': before['values']['kx'] if known else c.tp.kx}, ci={},
            identified={'kx': False},
            notes={'kx': 'track 모드: ' + ('이전 full 피팅의 값' if known else '사전값 고정')})
    else:
        kx = tyres.fit_kx(runs, c.vp, c.tp, servo_values, c.limits,
                          resistance_d['values'], n_boot=n_boot)
    log(f'fitting the tyres ({mode} mode, drive force: {drive_force})')
    main = tyres.fit_tyres(runs, c.vp, c.tp, servo_values, c.limits, mode=mode,
                           kx=kx.values['kx'], drive_force=drive_force, n_boot=n_boot)
    results = {
        'servo': servo_d, 'speed': speed_d, 'resistance': resistance_d,
        'kx': _fit_dict(kx, {'kx': c.tp.kx}),
        'tyres': {name: _axle_dict(fit) for name, fit in main.axles.items()},
        'drive_force': drive_force}
    for axle, fit in main.axles.items():
        points = main.points[axle]
        for key in ('alpha', 'y', 'vx', 'segment', 'x0', 'lateral'):
            arrays[f'{axle}_{key}'] = points[key]
        low, high = fit.band(ALPHA_GRID)
        negative_low, negative_high = fit.band(-ALPHA_GRID)
        arrays[f'{axle}_band_low'], arrays[f'{axle}_band_high'] = low, high
        arrays[f'{axle}_band_negative'] = np.stack([negative_low, negative_high])
    arrays['alpha_grid'] = ALPHA_GRID

    if compare:
        comparison = {}
        for variant in DRIVE_FORCE:
            if variant == drive_force:
                other = main
            else:
                log(f'comparison: tyres with drive force "{variant}"')
                other = tyres.fit_tyres(runs, c.vp, c.tp, servo_values, c.limits, mode=mode,
                                        kx=kx.values['kx'], drive_force=variant,
                                        n_boot=20)
            comparison[variant] = {name: _axle_dict(f) for name, f in other.axles.items()}
        results['drive_force_comparison'] = comparison

    rows, traces = kinematic_inversion(runs, c.vp, c.limits, servo_values)
    results['kinematic_inversion'] = rows
    if traces:
        for key in ('t', 'kinematic', 'model', 'command'):
            arrays[f'servo_{key}'] = np.concatenate([t[key] - (t['t'][0] if key == 't' else 0)
                                                     + (100.0 * i if key == 't' else 0)
                                                     for i, t in enumerate(traces)])
        arrays['servo_segment'] = np.concatenate(
            [np.full(len(t['t']), t['segment']) for t in traces])
        if all(t['truth'] is not None for t in traces):
            arrays['servo_truth'] = np.concatenate([t['truth'] for t in traces])
    if servo_from is None and speed.traces:
        offset = 0.0
        parts = {k: [] for k in ('t', 'command', 'wheel', 'vx', 'model')}
        for trace in speed.traces:
            parts['t'].append(trace['t'] - trace['t'][0] + offset)
            offset = parts['t'][-1][-1] + 2.0
            for k in ('command', 'wheel', 'vx', 'model'):
                parts[k].append(trace[k])
        for k, v in parts.items():
            arrays[f'speed_{k}'] = np.concatenate(v)

    if c.truth:
        _against_truth(results, runs, c)
    return _plain(results), arrays


def _against_truth(results, runs, c):
    truth = c.truth
    results['truth'] = truth
    results['servo']['effective_truth'] = effective_servo(runs, truth['servo'], c.limits)
    for name, axle in results['tyres'].items():
        axle['against_truth'] = curve_metrics(
            axle['values'], truth['tyres'][name], axle['alpha_range'], prior=axle['prior'])
    for variant, axles in results.get('drive_force_comparison', {}).items():
        for name, axle in axles.items():
            axle['against_truth'] = curve_metrics(
                axle['values'], truth['tyres'][name], axle['alpha_range'])


def save(out, results, arrays):
    os.makedirs(out, exist_ok=True)
    with open(os.path.join(out, 'results.json'), 'w', encoding='utf-8') as handle:
        json.dump(results, handle, ensure_ascii=False, indent=1)
    np.savez_compressed(os.path.join(out, 'data.npz'), **arrays)


def load(out):
    with open(os.path.join(out, 'results.json'), encoding='utf-8') as handle:
        results = json.load(handle)
    with np.load(os.path.join(out, 'data.npz'), allow_pickle=False) as data:
        arrays = {k: data[k] for k in data.files}
    return results, arrays
