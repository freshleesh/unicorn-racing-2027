"""Robust least squares with block-bootstrap confidence intervals."""
import numpy as np
from scipy.optimize import least_squares


def solve(residual, theta, lower, upper, steps, f_scale=2.0, max_nfev=60):
    lower, upper, steps = (np.asarray(a, float) for a in (lower, upper, steps))
    theta = np.clip(np.asarray(theta, float), lower, upper)

    def jac(x):
        return jacobian(residual, x, lower, upper, steps)

    return least_squares(residual, theta, jac=jac, bounds=(lower, upper), loss='soft_l1',
                         f_scale=f_scale, x_scale=steps * 10, max_nfev=max_nfev)


def jacobian(residual, x, lower, upper, steps):
    columns = []
    for i, h in enumerate(steps):
        high, low = np.array(x, float), np.array(x, float)
        high[i] = min(x[i] + h, upper[i])
        low[i] = max(x[i] - h, lower[i])
        columns.append((residual(high) - residual(low)) / (high[i] - low[i]))
    return np.array(columns).T


def block_ids(times, block=1.0):
    return np.unique(np.floor(np.asarray(times) / block), return_inverse=True)[1]


def bootstrap(residual, solution, lower, upper, steps, blocks, n=300, seed=0, f_scale=2.0):
    x = np.asarray(solution, float)
    r = residual(x)
    j = jacobian(residual, x, np.asarray(lower, float), np.asarray(upper, float),
                 np.asarray(steps, float))
    w = 1.0 / np.sqrt(1.0 + (r / f_scale) ** 2)
    jw, rw = j * np.sqrt(w)[:, None], r * np.sqrt(w)
    blocks = np.asarray(blocks)
    count = int(blocks.max()) + 1
    h = np.zeros((count, len(x), len(x)))
    g = np.zeros((count, len(x)))
    for b in range(count):
        k = blocks == b
        h[b] = jw[k].T @ jw[k]
        g[b] = jw[k].T @ rw[k]
    g_total = g.sum(axis=0)
    ridge = np.diag(1e-9 * np.maximum(np.diag(h.sum(axis=0)), 1e-12))
    rng = np.random.default_rng(seed)
    out = np.empty((n, len(x)))
    for i in range(n):
        pick = np.bincount(rng.integers(0, count, count), minlength=count)
        step = np.linalg.solve(np.tensordot(pick, h, 1) + ridge,
                               pick @ g - g_total)
        out[i] = np.clip(x - step, lower, upper)
    return out


def interval(samples, value):
    low, high = np.percentile(samples, [2.5, 97.5])
    return (float(min(low, value)), float(max(high, value)))
