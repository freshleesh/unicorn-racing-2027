"""Lateral tyre fit: Magic Formula per axle."""
import dataclasses

import numpy as np
from scipy.signal import butter, filtfilt
from unicorn_identification import actuators, stats
import unicorn_identification_vd as vd

PARAMS = ('B', 'C', 'D', 'E')
BOUNDS = {'B': (1.0, 25.0, 0.02), 'C': (1.0, 2.4, 0.005), 'D': (0.4, 1.8, 0.002),
          'E': (-5.0, 1.0, 0.01), 'stiffness': (0.3, 3.0, 0.004), 'peak': (0.4, 1.8, 0.002)}
MIN_SAMPLES = 50
REGION_SAMPLES = 60
PEAK_REACH = 0.7
SHAPE_REACH = 1.2
BIN = 0.025                 # [rad] slip-angle bins for the balancing weights


def magic(alpha, B, C, D, E):
    x = B * np.asarray(alpha)
    return D * np.sin(C * np.arctan(x - E * (x - np.arctan(x))))


def curve(values, alpha):
    return magic(alpha, *(values[k] for k in PARAMS))


def peak(values, limit=1.2):
    """(peak Fy/Fz, its slip angle); inf if still rising at `limit` rad."""
    alpha = np.linspace(0.0, limit, 2401)
    y = curve(values, alpha)
    i = int(np.argmax(y))
    if i == len(alpha) - 1:
        return float(y[i]), float('inf')
    return float(y[i]), float(alpha[i])


def slip_angles(vp, vx, vy, r, delta):
    front = delta - np.arctan2(vy + vp.lf * r, vx)
    rear = -np.arctan2(vy - vp.lr * r, vx)
    return front, rear


def axle_forces(vp, delta, ay, rdot, fx_front):
    """Lateral axle forces (wheel frame) from a_y, r_dot and the front drive force."""
    wheelbase = vp.lf + vp.lr
    front_body = (vp.lr * vp.m * ay + vp.Iz * rdot) / wheelbase
    rear = (vp.lf * vp.m * ay - vp.Iz * rdot) / wheelbase
    return {'fy_front': (front_body - fx_front * np.sin(delta)) / np.cos(delta),
            'fy_rear': rear}


@dataclasses.dataclass
class AxleFit:
    values: dict
    prior: dict
    ci: dict
    identified: dict
    notes: dict
    scales: dict
    scales_ci: dict
    alpha_range: float
    n: int
    rmse: float
    samples: np.ndarray

    def band(self, alpha):
        curves = np.array([magic(alpha, *row) for row in self.samples])
        low, high = np.percentile(curves, [2.5, 97.5], axis=0)
        best = curve(self.values, alpha)
        return np.minimum(low, best), np.maximum(high, best)


def _weights(alpha):
    index = np.minimum((np.abs(alpha) / BIN).astype(int), 400)
    counts = np.bincount(index)[index]
    return np.clip(np.sqrt(np.median(counts) / counts), 0.3, 4.0)


def circle_scale(f, x0, mu):
    if mu is None:
        return np.ones_like(f)
    return np.minimum(1.0, mu / np.maximum(np.hypot(x0, f), 1e-9))


def measured_ratio(values, alpha, x0, tan_steer, mu):
    f = curve(values, alpha)
    cap = None if mu is None else max(mu, values['D'])
    return circle_scale(f, x0, cap) * (f + x0 * tan_steer)


def lateral_equivalent(values, alpha, y, x0, tan_steer, mu):
    cap = None if mu is None else max(mu, values['D'])
    k = circle_scale(curve(values, alpha), x0, cap)
    return y / k - x0 * tan_steer


def fit_axle(alpha, y, sigma_alpha, t, prior, mode='full', x0=None, tan_steer=None, mu=None,
             n_boot=300):
    if mode not in ('full', 'track'):
        raise ValueError('mode must be full or track')
    prior = {k: float(prior[k]) for k in PARAMS}
    alpha, y, sigma_alpha = (np.asarray(a, float) for a in (alpha, y, sigma_alpha))
    x0 = np.zeros_like(alpha) if x0 is None else np.asarray(x0, float)
    tan_steer = np.zeros_like(alpha) if tan_steer is None else np.asarray(tan_steer, float)
    n = len(alpha)
    reach = float(np.percentile(np.abs(alpha), 99)) if n else 0.0
    if n < MIN_SAMPLES:
        reason = f'표본 {n}개 < {MIN_SAMPLES}: 사전값 고정'
        return AxleFit(dict(prior), prior, {}, dict.fromkeys(PARAMS, False),
                       {k: reason for k in PARAMS}, {'stiffness': 1.0, 'peak': 1.0}, {},
                       reach, n, float('nan'), np.array([[prior[k] for k in PARAMS]]))
    weights = _weights(alpha)
    blocks = stats.block_ids(t, 1.0)
    state = {'sigma_y': 0.05, 'denominator': None}

    def to_values(p):
        if mode == 'track':
            return {'B': prior['B'] * p['stiffness'] / p['peak'], 'C': prior['C'],
                    'D': prior['D'] * p['peak'], 'E': prior['E']}
        return {k: p[k] for k in PARAMS}

    def model(values):
        return measured_ratio(values, alpha, x0, tan_steer, mu)

    def solve(fixed, start):
        names = ('stiffness', 'peak') if mode == 'track' else PARAMS
        free = [k for k in names if k not in fixed]
        lower = [BOUNDS[k][0] for k in free]
        upper = [BOUNDS[k][1] for k in free]
        steps = [BOUNDS[k][2] for k in free]
        x = [start[k] for k in free]
        for _ in range(3):
            values = to_values({**fixed, **dict(zip(free, x))})
            slope = (curve(values, alpha + 1e-4) - curve(values, alpha - 1e-4)) / 2e-4
            state['denominator'] = np.sqrt(state['sigma_y'] ** 2 + (slope * sigma_alpha) ** 2)
            scale = weights * state['sigma_y'] / state['denominator']

            def residual(v, scale=scale):
                return (model(to_values({**fixed, **dict(zip(free, v))})) - y) \
                    * scale / state['sigma_y']

            solution = stats.solve(residual, x, lower, upper, steps, f_scale=1.5)
            x = solution.x
            error = model(to_values({**fixed, **dict(zip(free, x))})) - y
            flat = np.abs(slope * sigma_alpha) < state['sigma_y']
            spread = error[flat] if flat.sum() > MIN_SAMPLES else error
            state['sigma_y'] = float(max(1.4826 * np.median(np.abs(spread)), 0.01))
        draws = stats.bootstrap(residual, x, lower, upper, steps, blocks, n=n_boot,
                                f_scale=1.5)
        best = {**fixed, **dict(zip(free, (float(v) for v in x)))}
        full = []
        for row in draws:
            p = {**fixed, **dict(zip(free, row))}
            full.append([to_values(p)[k] for k in PARAMS])
        return best, free, draws, np.array(full)

    def covered(fraction, at):
        if not np.isfinite(at):
            return 0
        return int(np.sum(np.abs(alpha) > fraction * at))

    identified = dict.fromkeys(PARAMS, True)
    notes = {}
    if mode == 'track':
        identified.update({'C': False, 'E': False})
        notes['C'] = notes['E'] = 'track 모드: 곡선 모양은 사전값 고정'
        start, fixed = {'stiffness': 1.0, 'peak': 1.0}, {}
        best, free, draws, full = solve(fixed, start)
        _, at = peak(to_values(best))
        if covered(PEAK_REACH, at) < REGION_SAMPLES:
            identified['D'] = False
            notes['D'] = (f'정점 슬립각의 {PEAK_REACH:.0%} 너머 표본이 '
                          f'{covered(PEAK_REACH, at)}개: 정점 배율 1로 고정')
            best, free, draws, full = solve({'peak': 1.0}, best)
    else:
        best, free, draws, full = solve({}, prior)
        _, at_full = peak(best)
        shaped = solve({'C': prior['C'], 'E': prior['E']}, prior)
        _, at_shaped = peak(shaped[0])
        reference = max(at_full, 0.8 * at_shaped)
        if covered(SHAPE_REACH, reference) < REGION_SAMPLES:
            best, free, draws, full = shaped
            identified.update({'C': False, 'E': False})
            reason = (f'정점 너머({SHAPE_REACH:.1f}배) 표본이 '
                      f'{covered(SHAPE_REACH, reference)}개 < {REGION_SAMPLES}: 모양 사전값 고정')
            notes['C'] = notes['E'] = reason
            if covered(PEAK_REACH, at_shaped) < REGION_SAMPLES:
                identified['D'] = False
                notes['D'] = (f'정점 슬립각의 {PEAK_REACH:.0%} 너머 표본이 '
                              f'{covered(PEAK_REACH, at_shaped)}개: 사전값 고정')
                best, free, draws, full = solve(
                    {'C': prior['C'], 'D': prior['D'], 'E': prior['E']}, best)
    values = {k: float(v) for k, v in to_values(best).items()}
    for k in PARAMS:                    # values held at the prior are exactly the prior
        if not identified[k] and (mode == 'full' or k in ('C', 'E')):
            values[k] = prior[k]
    ci = {k: stats.interval(full[:, i], values[k]) for i, k in enumerate(PARAMS)
          if np.ptp(full[:, i]) > 0}
    stiffness = values['B'] * values['C'] * values['D'] / (prior['B'] * prior['C'] * prior['D'])
    scales = {'stiffness': float(stiffness), 'peak': float(peak(values)[0] / peak(prior)[0])}
    scales_ci = {name: stats.interval(draws[:, i], best[name])
                 for i, name in enumerate(free) if name in scales}
    for name, (low, high, _) in BOUNDS.items():
        if name in free and (best[name] - low < 1e-6 or high - best[name] < 1e-6):
            key = {'stiffness': 'B', 'peak': 'D'}.get(name, name)
            notes[key] = '탐색 범위의 끝에 닿음: 값 하나가 아니라 곡선 전체로 판단할 것'
    rmse = float(np.sqrt(np.mean((model(values) - y) ** 2)))
    return AxleFit(values, prior, ci, identified, notes, scales, scales_ci, reach, n, rmse, full)


RATE = 100.0


def lowpass(x, cutoff, rate=RATE):
    b, a = butter(4, cutoff / (rate / 2))
    return filtfilt(b, a, x)


def prepare(run, vp, tp, servo, limits, cutoff=9.0):
    s = run.signals
    grid = np.arange(s['t'][0], s['t'][-1], 1.0 / RATE)
    out = {'t': grid}
    delta = actuators.servo_angle(run, grid, servo, limits)
    out['delta'] = lowpass(delta, cutoff)
    for key in ('vx', 'vy', 'r', 'rdot', 'ax', 'ay', 'wheel'):
        out[key] = lowpass(np.interp(grid, s['t'], s[key]), cutoff)
    for key in ('std_vy', 'std_vx', 'dead_reckoning'):
        out[key] = np.interp(grid, s['t'], s[key]) if key in s else np.zeros_like(grid)
    forces = vd.forces(vp, tp, out['vx'], out['vy'], out['r'], out['delta'], out['wheel'],
                       out['ax'])
    for key in ('fx_front', 'fx_rear', 'fz_front', 'fz_rear', 'slip_front', 'slip_rear'):
        out[key] = np.asarray(forces[key])
    labels = np.full(len(grid), -1)
    for i, segment in enumerate(run.segments):
        labels[(grid >= segment.t0) & (grid <= segment.t1)] = i
    out['label'] = labels
    return out


@dataclasses.dataclass
class TyreResult:
    axles: dict
    points: dict
    drive_force: str


def fit_tyres(runs, vp, tp, servo, limits, mode='full', kx=None, drive_force='wheel',
              priors=None, v_min=1.5, max_x0=None, small_ax=0.5, every=4, n_boot=300):
    if drive_force not in ('wheel', 'small_ax', 'none'):
        raise ValueError('drive_force: wheel | small_ax | none')
    model = tp.copy()
    if kx is not None:
        model.kx = kx
    columns = {axle: {k: [] for k in ('alpha', 'y', 'sigma_alpha', 't', 'x0', 'tan_steer',
                                      'vx', 'segment')} for axle in ('front', 'rear')}
    for number, run in enumerate(runs):
        d = prepare(run, vp, model, servo, limits)
        forces = axle_forces(vp, d['delta'], d['ay'], d['rdot'], 0.0 * d['t'])
        alpha = dict(zip(('front', 'rear'),
                         slip_angles(vp, np.maximum(d['vx'], 0.5), d['vy'], d['r'],
                                     d['delta'])))
        usable = (d['vx'] > v_min) & (d['dead_reckoning'] < 0.5) \
            & (d['t'] > d['t'][0] + 0.5) & (d['t'] < d['t'][-1] - 0.5)
        if drive_force == 'small_ax':
            usable &= np.abs(d['ax']) < small_ax
        sigma = np.hypot(0.7 * d['std_vy'] / np.maximum(d['vx'], 1.0), 0.005)
        names = np.array([run.segments[i].name if i >= 0 else '' for i in range(-1, len(
            run.segments))])
        for axle in ('front', 'rear'):
            fz = np.maximum(d[f'fz_{axle}'], 1.0)
            ratio = np.clip(model.kx * d[f'slip_{axle}'], -model.mu, model.mu) \
                if drive_force == 'wheel' else 0.0 * d['t']
            keep = usable if max_x0 is None else usable & (np.abs(ratio) <= max_x0)
            tan_steer = np.tan(d['delta']) if axle == 'front' else 0.0 * d['t']
            index = np.flatnonzero(keep)[::every]
            c = columns[axle]
            c['alpha'].append(alpha[axle][index])
            c['y'].append((forces[f'fy_{axle}'] / fz)[index])
            c['sigma_alpha'].append(sigma[index])
            c['t'].append(d['t'][index] - d['t'][0] + 10000.0 * number)
            c['x0'].append(ratio[index])
            c['tan_steer'].append(tan_steer[index])
            c['vx'].append(d['vx'][index])
            labels = np.clip(d['label'][index] + 1, 0, None)
            c['segment'].append(names[labels])
    axles, points = {}, {}
    for axle in ('front', 'rear'):
        p = {k: np.concatenate(v) for k, v in columns[axle].items()}
        points[axle] = p
        shape = getattr(tp, axle)
        prior = priors[axle] if priors else {k: getattr(shape, k) for k in PARAMS}
        mu = tp.mu if drive_force == 'wheel' else None
        axles[axle] = fit_axle(p['alpha'], p['y'], p['sigma_alpha'], p['t'], prior, mode=mode,
                               x0=p['x0'], tan_steer=p['tan_steer'], mu=mu, n_boot=n_boot)
        p['lateral'] = lateral_equivalent(axles[axle].values, p['alpha'], p['y'], p['x0'],
                                          p['tan_steer'], mu)
    return TyreResult(axles, points, drive_force)


def fit_kx(runs, vp, tp, servo, limits, resistance, n_boot=300):
    rows, times = [], []
    for number, run in enumerate(runs):
        d = prepare(run, vp, tp, servo, limits, cutoff=5.0)
        keep = (np.abs(d['delta']) < 0.03) & (d['vx'] > 1.5) \
            & (np.abs(d['ax']) < 0.7 * tp.mu * vp.g)
        for t0, t1 in run.coast:
            keep &= ~((d['t'] >= t0) & (d['t'] <= t1))
        x = d['slip_front'] * d['fz_front'] + d['slip_rear'] * d['fz_rear']
        y = vp.m * (d['ax'] + resistance['rolling_accel']
                    + resistance['drag'] * d['vx'] ** 2)
        index = np.flatnonzero(keep)[::4]
        rows.append(np.stack([x[index], y[index], d['ax'][index]], axis=1))
        times.append(d['t'][index] - d['t'][0] + 10000.0 * number)
    data = np.concatenate(rows)
    hard = int(np.sum(np.abs(data[:, 2]) > 2.0))
    if hard < REGION_SAMPLES:
        return actuators.unidentified(
            {'kx': tp.kx}, ('kx',), f'직선에서 |a_x| > 2 m/s² 표본 {hard}개: 사전값 고정')

    scale = 0.005 * vp.m * vp.g

    def residual(p):
        return (data[:, 0] - p[0] * data[:, 1]) / scale

    lower, upper, step = [1.0 / 80.0], [0.5], [2e-4]
    solution = stats.solve(residual, [1.0 / tp.kx], lower, upper, step)
    draws = stats.bootstrap(residual, solution.x, lower, upper, step,
                            stats.block_ids(np.concatenate(times)), n=n_boot)
    compliance = float(solution.x[0])
    value = 1.0 / compliance
    low, high = stats.interval(1.0 / draws[:, 0], value)
    explained = 1.0 - np.var(data[:, 0] - compliance * data[:, 1]) / np.var(data[:, 0])
    if (high - low) > 0.4 * value or explained < 0.5:
        return actuators.unidentified(
            {'kx': tp.kx}, ('kx',),
            f'종방향 식의 설명력 {explained:.2f}, 신뢰구간 {low:.1f}–{high:.1f}: 사전값 고정')
    return actuators.Fit(values={'kx': value}, ci={'kx': (low, high)},
                         identified={'kx': True}, notes={},
                         extra={'explained': float(explained)})
