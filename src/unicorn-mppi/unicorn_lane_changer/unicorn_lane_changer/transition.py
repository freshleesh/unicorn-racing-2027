"""Reference line that leaves one line at the car and joins another one, in offsets from the base line."""
from dataclasses import dataclass

import numpy as np

from unicorn_lane_changer.geometry import curvature, steps


@dataclass
class TransitionConfig:
    """`length` is for changing to a lane, the `recovery_` values for going back to the raceline."""
    length: float = 2.5         # [m] fixed; made longer only where the steering could not follow
    max_length: float = 5.0     # [m]
    kappa_max: float = 1.0      # [1/m] 0.38 rad of steering give 1.2; the rest is for the controller
    max_braking: float = 5.0    # [m] driven on the old line first when the car is too fast for the turn
    recovery_min_length: float = 4.0    # [m]
    recovery_max_length: float = 8.0    # [m]
    recovery_speed_loss: float = 0.1    # accepted share of speed lost to the extra curvature
    recovery_curvature_margin: float = 0.05  # share above the lanes' limit; lanes sit on it in bends
    recovery_length_cost: float = 0.03  # [1/m] score per metre when no length keeps the speed
    length_step: float = 0.5    # [m]
    offset_length: float = 3.0  # [m] the car's distance to the old line fades out over this at most
    behind: float = 1.0         # [m] the old line is kept this far behind the car
    rejoin: float = 4.0         # [m] and closed smoothly behind that, for a car that comes round again


@dataclass
class Reference:
    d: np.ndarray
    v: np.ndarray
    length: float = 0.0         # [m] of the transition part, braking included; 0 = a plain line
    braking: float = 0.0        # [m] of it on the old line
    start_s: float = 0.0


def smoothstep(u):
    u = np.clip(u, 0.0, 1.0)
    return u ** 3 * (10.0 - 15.0 * u + 6.0 * u ** 2)


def limit_speed(cap, kappa, ds, a_y, a_acc, a_dec):
    """Braking (backward) and acceleration (forward) passes of a closed line inside the friction ellipse."""
    v, n = cap.copy(), len(cap)

    def available(speed, k, a):
        return a * np.sqrt(max(0.0, 1.0 - (speed * speed * k / a_y) ** 2))

    for j in range(2 * n, -1, -1):
        i, k = j % n, (j + 1) % n
        v[i] = min(v[i], np.sqrt(v[k] ** 2 + 2.0 * available(v[k], kappa[k], a_dec) * ds[i]))
    for j in range(2 * n + 1):
        i, k = j % n, (j - 1) % n
        v[i] = min(v[i], np.sqrt(v[k] ** 2 + 2.0 * available(v[k], kappa[k], a_acc) * ds[k]))
    return v


class _Blend:
    """The line from `old` to `target` for a given braking distance and length."""

    def __init__(self, lanes, old, target, s, car_d, config):
        self.lanes, self.old, self.target, self.config = lanes, old, target, config
        self.offset = car_d - lanes.base.at(old.d, s)
        self.ahead = lanes.base.ahead(s)
        self.back = lanes.base.length - self.ahead

    def _share(self, start, distance):
        c = self.config
        kept = 1.0 - smoothstep((self.ahead - start) / distance)
        closing = self.back <= c.behind + c.rejoin
        kept[closing] = 1.0 - smoothstep((self.back[closing] - c.behind) / c.rejoin)
        return kept

    def make(self, braking, length):
        """(d, wanted speed, speed limit of the curvature, curvature, points, mask of the transition part)"""
        old, target, limits = self.old, self.target, self.lanes.limits
        share = self._share(braking, length)
        # Not clipped to the corridor: a mix of two lines inside it stays inside, and cutting off the
        # car's own offset would put a kink into the line.
        fade = self._share(0.0, min(braking + length, self.config.offset_length))
        d = target.d + share * (old.d - target.d) + fade * self.offset
        xy = self.lanes.base.points(d)
        kappa = curvature(xy)
        # Never driven (the reference is replaced before the car is back), so it must not slow the car either.
        kappa[self.back <= self.config.behind + self.config.rejoin] = 0.0
        possible = np.sqrt(limits['a_y'] / np.maximum(np.abs(kappa), 1e-6))
        return d, share * old.v + (1.0 - share) * target.v, possible, kappa, xy, self.ahead <= braking + length

    def entry_speed(self, possible, kappa, xy, part):
        """Highest speed at the car from which the brakes still meet every speed limit of the part."""
        limits, order = self.lanes.limits, np.argsort(self.ahead)[:int(part.sum())]
        ds, v = steps(xy), np.inf
        for i in order[::-1]:
            used = min(v, possible[i]) ** 2 * abs(kappa[i]) / limits['a_y']
            braking = limits['a_dec'] * np.sqrt(max(0.0, 1.0 - used ** 2))
            v = min(possible[i], np.sqrt(v * v + 2.0 * braking * ds[i]))
        return float(v)

    def speed(self, wanted, possible, kappa, xy):
        limits = self.lanes.limits
        return limit_speed(np.minimum(possible, wanted), kappa, steps(xy),
                           limits['a_y'], limits['a_acc'], limits['a_dec'])


def _lengths(first, last, step):
    return np.arange(first, max(first, last) + 1e-6, step)


def plan_change(lanes, old, target_line, s, car_d, speed, config):
    """To a lane: `config.length`, after as much braking on the old line as the speed of the car needs."""
    blend = _Blend(lanes, old, Reference(lanes.d[target_line], lanes.v[target_line]), s, car_d, config)
    allowed = max(config.kappa_max, lanes.limits['kappa_max'])
    best = None
    for length in _lengths(config.length, config.max_length, config.length_step):
        for braking in np.arange(0.0, config.max_braking + 1e-6, 0.25):
            d, wanted, possible, kappa, xy, part = blend.make(braking, length)
            over = max(float(np.abs(kappa[part]).max()) - allowed, 0.0)
            too_fast = max(speed - blend.entry_speed(possible, kappa, xy, part), 0.0)
            if best is None or (over, too_fast) < best[0]:
                best = ((over, too_fast), braking, length, d, wanted, possible, kappa, xy)
            if over > 0.0 or too_fast == 0.0:
                break
        if over == 0.0:
            break
    _, braking, length, d, *rest = best
    return Reference(d, blend.speed(*rest), float(braking + length), float(braking), float(s))


def plan_recovery(lanes, old, target_line, s, car_d, config):
    """To the raceline: the shortest length whose curvature is drivable and costs little speed; if there
    is none, the best trade of speed and length."""
    blend = _Blend(lanes, old, Reference(lanes.d[target_line], lanes.v[target_line]), s, car_d, config)
    allowed = lanes.limits['kappa_max'] * (1.0 + config.recovery_curvature_margin)
    best = None
    for length in _lengths(config.recovery_min_length, config.recovery_max_length, config.length_step):
        d, wanted, possible, kappa, xy, part = blend.make(0.0, length)
        ratio = float(np.min(np.minimum(possible, wanted)[part] / wanted[part]))
        over = max(float(np.abs(kappa[part]).max()) / allowed - 1.0, 0.0)
        score = ratio - 10.0 * over - config.recovery_length_cost * length
        fits = over == 0.0 and ratio >= 1.0 - config.recovery_speed_loss
        if best is None or score > best[0] or fits:
            best = (score, length, d, wanted, possible, kappa, xy)
        if fits:
            break
    _, length, d, *rest = best
    return Reference(d, blend.speed(*rest), float(length), 0.0, float(s))
