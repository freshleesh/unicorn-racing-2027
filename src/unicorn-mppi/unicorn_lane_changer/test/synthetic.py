import numpy as np

from unicorn_lane_changer.geometry import BaseLine
from unicorn_lane_changer.lane_set import LaneSet

LIMITS = {'a_y': 4.0, 'a_acc': 3.0, 'a_dec': 3.0, 'kappa_max': 0.9}


def stadium(straight=8.0, radius=2.5, step=0.1):
    """Counter-clockwise oval, starting at the lower straight."""
    n, m = int(straight / step), int(np.pi * radius / step)
    x, a = np.arange(n) * step, np.arange(m) * np.pi / m
    return np.vstack([
        np.column_stack([x, 0.0 * x]),
        np.column_stack([straight + radius * np.sin(a), radius - radius * np.cos(a)]),
        np.column_stack([straight - x, 0.0 * x + 2.0 * radius]),
        np.column_stack([-radius * np.sin(a), radius + radius * np.cos(a)])])


def lanes(half_width=0.8, speed=3.0):
    base = BaseLine(stadium())
    offsets = np.vstack([np.zeros(base.n), np.linspace(half_width, -half_width, 5)[:, None] * np.ones(base.n)])
    ones = np.ones(base.n)
    corridor = {'lower': -half_width * ones, 'upper': half_width * ones,
                'wall_left': (half_width + 0.3) * ones, 'wall_right': (half_width + 0.3) * ones}
    return LaneSet(base, offsets, np.full(offsets.shape, speed), corridor, LIMITS)
