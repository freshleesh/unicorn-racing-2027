"""Actuator fits: steering servo and mapping, speed loop, resistance."""
import dataclasses

import numpy as np
from unicorn_identification import stats
import unicorn_identification_vd as vd

SERVO_KEYS = ('delay', 'tau', 'rate', 'gain', 'offset')
SERVO_BOUNDS = {'delay': (0.0, 0.12, 0.002), 'tau': (0.002, 0.15, 0.002),
                'rate': (0.5, 12.0, 0.05), 'gain': (0.7, 1.3, 0.004),
                'offset': (-0.1, 0.1, 0.001), 'cf': (0.3, 4.0, 0.02), 'cr': (0.3, 4.0, 0.02)}
SPEED_KEYS = ('tau_accel', 'tau_decel', 'accel_limit', 'decel_limit')
SPEED_BOUNDS = {'delay': (0.0, 0.15, 0.003), 'tau_accel': (0.02, 1.0, 0.005),
                'tau_decel': (0.02, 1.0, 0.005), 'accel_limit': (1.0, 20.0, 0.05),
                'decel_limit': (1.0, 25.0, 0.05)}
SIGMA_R = 0.03            # [rad/s] scale of the yaw-rate residual
SIGMA_WHEEL = 0.05        # [m/s]
LIMITED_SECONDS = 0.15    # a limit must act this long to be identified
CLUTCH_SLIP = 0.15
CLUTCH_ACCEL = 3.0


@dataclasses.dataclass
class Fit:
    values: dict
    ci: dict
    identified: dict
    notes: dict
    rmse: float = float('nan')
    extra: dict = dataclasses.field(default_factory=dict)
    traces: list = dataclasses.field(default_factory=list)


def unidentified(prior, keys, reason):
    return Fit(values=dict(prior), ci={}, identified=dict.fromkeys(keys, False),
               notes={k: reason for k in keys})


def _slices(runs, kinds, margin=0.0):
    out = []
    for run in runs:
        for segment in run.segments:
            if segment.kind in kinds:
                mask = run.window(segment.t0, segment.t1 + margin)
                if mask.sum() > 20:
                    out.append((run, segment, mask))
    return out


def command_at(run, values, t):
    index = np.clip(np.searchsorted(run.cmd_t, t, side='right') - 1, 0, len(run.cmd_t) - 1)
    return values[index]


def servo_angle(run, grid, servo, limits):
    first = command_at(run, run.cmd_steer, grid[0] - servo['delay'])
    initial = float(np.clip(servo['gain'] * first + servo['offset'], *limits))
    return np.asarray(vd.servo_response(
        grid, run.cmd_t, run.cmd_steer, servo['delay'], servo['tau'], servo['rate'],
        servo['gain'], servo['offset'], limits[0], limits[1], initial))


def scaled_tyres(tp, cf, cr):
    out = tp.copy()
    front, rear = out.front.copy(), out.rear.copy()
    front.B, rear.B = front.B * cf, rear.B * cr
    out.front, out.rear = front, rear
    return out


def _fit(residual, keys, start, bounds, fixed, times, n_boot=300):
    free = [k for k in keys if k not in fixed]
    lower = [bounds[k][0] for k in free]
    upper = [bounds[k][1] for k in free]
    steps = [bounds[k][2] for k in free]

    def vector(x):
        return residual({**fixed, **dict(zip(free, x))})

    solution = stats.solve(vector, [start[k] for k in free], lower, upper, steps)
    samples = stats.bootstrap(vector, solution.x, lower, upper, steps,
                              stats.block_ids(times, 1.0), n=n_boot)
    values = {**fixed, **{k: float(v) for k, v in zip(free, solution.x)}}
    ci = {k: stats.interval(samples[:, i], values[k]) for i, k in enumerate(free)}
    at_bound = [k for i, k in enumerate(free)
                if min(solution.x[i] - lower[i], upper[i] - solution.x[i]) < 1e-6]
    return values, ci, solution, at_bound


def fit_servo(runs, vp, tp, prior, limits, fit_scales=True, n_boot=300):
    pieces = _slices(runs, ('steer_steps',))
    if not pieces:
        return unidentified(prior, SERVO_KEYS, '저속 계단 조향 구간이 없음: 사전값 고정')
    times = np.concatenate([run.signals['t'][m] + 1000.0 * i
                            for i, (run, _, m) in enumerate(pieces)])

    def predict(run, mask, p):
        s = run.signals
        grid = s['t'][mask]
        delta = servo_angle(run, grid, p, limits)
        model = scaled_tyres(tp, p['cf'], p['cr'])
        vy, r = vd.bicycle(vp, model, grid, delta, s['vx'][mask], s['wheel'][mask],
                           s['ax'][mask], s['vy'][mask][0], s['r'][mask][0])
        return delta, np.asarray(r), np.asarray(vy)

    def residual(p):
        return np.concatenate([(predict(run, m, p)[1] - run.signals['r'][m]) / SIGMA_R
                               for run, _, m in pieces])

    keys = (*SERVO_KEYS, 'cf', 'cr')
    scales = {} if fit_scales else {'cf': 1.0, 'cr': 1.0}
    start = {**prior, 'cf': 1.0, 'cr': 1.0}
    values, ci, solution, at_bound = _fit(
        residual, keys, start, SERVO_BOUNDS, scales, times, n_boot)
    identified = dict.fromkeys(SERVO_KEYS, True)
    notes = {}

    limited = 0.0
    for run, _, mask in pieces:
        grid = run.signals['t'][mask]
        free_servo = {**values, 'rate': 1e3}
        delta = servo_angle(run, grid, values, limits)
        target = servo_angle(run, grid, {**free_servo, 'tau': 1e-6}, limits)
        demanded = np.abs(target - delta) / values['tau']
        limited += float(np.sum(np.diff(grid, prepend=grid[0])[demanded > 1.05 * values['rate']]))
    if limited < LIMITED_SECONDS or 'rate' in at_bound:
        fixed = {**scales, 'rate': prior['rate']}
        values, ci, solution, at_bound = _fit(
            residual, keys, {**values, 'rate': prior['rate']}, SERVO_BOUNDS, fixed, times,
            n_boot)
        identified['rate'] = False
        notes['rate'] = f'속도 제한이 걸린 시간 {limited:.2f} s < {LIMITED_SECONDS} s: 사전값 고정'
    for key in at_bound:
        if key in identified:
            notes[key] = '탐색 범위의 끝에서 멈춤: 값을 믿지 말 것'
            identified[key] = False
    traces = []
    for run, segment, mask in pieces:
        delta, r, vy = predict(run, mask, values)
        traces.append({'run': run.name, 'segment': segment.name, 't': run.signals['t'][mask],
                       'delta': delta, 'r_model': r})
    return Fit(values={k: values[k] for k in SERVO_KEYS},
               ci={k: v for k, v in ci.items() if k in SERVO_KEYS}, identified=identified,
               notes=notes, rmse=float(np.sqrt(np.mean(solution.fun ** 2)) * SIGMA_R),
               extra={'cf': values['cf'], 'cr': values['cr'], 'limited_seconds': limited},
               traces=traces)


def clutch_slip(signals, mask):
    ratio = np.abs(signals['wheel'][mask] - signals['vx'][mask]) \
        / np.maximum(np.abs(signals['vx'][mask]), 1.0)
    ax = signals.get('ax')
    hard = np.abs(ax[mask]) > CLUTCH_ACCEL if ax is not None else True
    return (ratio > CLUTCH_SLIP) & hard


def fit_speed(runs, prior, v_switch, n_boot=300):
    pieces = _slices(runs, ('speed_steps',))
    if not pieces:
        return unidentified(prior, SPEED_KEYS, '직선 속도 계단 구간이 없음: 사전값 고정')
    times = np.concatenate([run.signals['t'][m] + 1000.0 * i
                            for i, (run, _, m) in enumerate(pieces)])
    keep = np.concatenate([~clutch_slip(run.signals, m) for run, _, m in pieces])

    def predict(run, mask, p):
        grid = run.signals['t'][mask]
        return np.asarray(vd.speed_response(
            grid, run.cmd_t, run.cmd_speed, p['delay'], p['tau_accel'], p['tau_decel'],
            p['accel_limit'], p['decel_limit'], v_switch, run.signals['wheel'][mask][0]))

    def residual(p):
        out = np.concatenate([(predict(run, m, p) - run.signals['wheel'][m]) / SIGMA_WHEEL
                              for run, _, m in pieces])
        return out * keep

    keys = ('delay', *SPEED_KEYS)
    start = {'delay': 0.01, **{k: prior[k] for k in SPEED_KEYS}}
    start['accel_limit'] = min(start['accel_limit'], 6.0)
    start['decel_limit'] = min(start['decel_limit'], 8.0)
    values, ci, solution, at_bound = _fit(residual, keys, start, SPEED_BOUNDS, {}, times, n_boot)

    limited = {'accel_limit': 0.0, 'decel_limit': 0.0}
    for run, _, mask in pieces:
        grid = run.signals['t'][mask]
        model = predict(run, mask, values)
        error = command_at(run, run.cmd_speed, grid - values['delay']) - model
        dt = np.diff(grid, prepend=grid[0])
        accelerating = error / values['tau_accel'] > 1.05 * values['accel_limit']
        braking = -error / values['tau_decel'] > 1.05 * values['decel_limit']
        limited['accel_limit'] += float(np.sum(dt[accelerating]))
        limited['decel_limit'] += float(np.sum(dt[braking]))
    identified = dict.fromkeys(SPEED_KEYS, True)
    notes = {}
    fixed = {}
    for key, seconds in limited.items():
        if seconds < LIMITED_SECONDS or key in at_bound:
            fixed[key] = prior[key]
            identified[key] = False
            notes[key] = f'제한이 걸린 시간 {seconds:.2f} s < {LIMITED_SECONDS} s: 사전값 고정'
    if fixed:
        values, ci, solution, at_bound = _fit(
            residual, keys, {**values, **fixed}, SPEED_BOUNDS, fixed, times, n_boot)
    for key in at_bound:
        if key in identified:
            identified[key] = False
            notes[key] = '탐색 범위의 끝에서 멈춤: 값을 믿지 말 것'
    traces = [{'run': run.name, 'segment': segment.name, 't': run.signals['t'][mask],
               'command': command_at(run, run.cmd_speed, run.signals['t'][mask]),
               'wheel': run.signals['wheel'][mask], 'vx': run.signals['vx'][mask],
               'model': predict(run, mask, values)} for run, segment, mask in pieces]
    return Fit(values={k: values[k] for k in SPEED_KEYS},
               ci={k: v for k, v in ci.items() if k in SPEED_KEYS}, identified=identified,
               notes=notes, rmse=float(np.sqrt(np.mean(solution.fun ** 2)) * SIGMA_WHEEL),
               extra={'delay': values['delay'], 'excluded_clutch': int((~keep).sum()),
                      'limited_seconds': limited}, traces=traces)


def _coast_model(t, v0, rolling, drag):
    v = np.empty_like(t)
    v[0] = v0
    for i in range(1, len(t)):
        v[i] = v[i - 1] - (t[i] - t[i - 1]) * (rolling + drag * v[i - 1] ** 2)
    return v


def fit_resistance(runs, prior, n_boot=300):
    keys = ('rolling_accel', 'drag')
    pieces = []
    for run in runs:
        for t0, t1 in run.coast:
            mask = run.window(t0 + 0.2, t1) & (run.signals['vx'] > 1.0)
            if mask.sum() > 50:
                pieces.append((run, mask))
    if not pieces:
        return unidentified(prior, keys, '타력 주행 구간이 없음: 사전값 고정')
    times = np.concatenate([run.signals['t'][m] + 1000.0 * i
                            for i, (run, m) in enumerate(pieces)])
    names = [f'v0_{i}' for i in range(len(pieces))]
    bounds = {'rolling_accel': (0.0, 3.0, 0.01), 'drag': (0.0, 0.2, 0.0005),
              **{n: (0.0, 25.0, 0.01) for n in names}}
    start = {'rolling_accel': 0.2, 'drag': 0.005,
             **{n: float(run.signals['vx'][m][0]) for n, (run, m) in zip(names, pieces)}}

    def residual(p):
        return np.concatenate([
            (_coast_model(run.signals['t'][m], p[n], p['rolling_accel'], p['drag'])
             - run.signals['vx'][m]) / 0.02 for n, (run, m) in zip(names, pieces)])

    values, ci, solution, _ = _fit(
        residual, (*keys, *names), start, bounds, {}, times, n_boot)
    identified = dict.fromkeys(keys, True)
    notes = {}
    width = ci['drag'][1] - ci['drag'][0]
    if width > max(0.008, values['drag']):
        fixed = {'drag': prior['drag']}
        values, ci, solution, _ = _fit(
            residual, (*keys, *names), values, bounds, fixed, times, n_boot)
        identified['drag'] = False
        notes['drag'] = (f'타력 주행의 속도 범위가 좁아 공기 저항을 구분하지 못함(신뢰구간 폭 '
                         f'{width:.4f}): 사전값 고정, 구름 저항에 합쳐짐')
    return Fit(values={k: values[k] for k in keys},
               ci={k: v for k, v in ci.items() if k in keys}, identified=identified,
               notes=notes, rmse=float(np.sqrt(np.mean(solution.fun ** 2)) * 0.02))
