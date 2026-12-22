"""Reference line that leaves one line at the car and joins another one, in offsets from the base line."""
from dataclasses import dataclass

import numpy as np

from unicorn_lane_changer.geometry import curvature, steps


@dataclass
class TransitionConfig:
    min_length: float = 1.5     # [m]
    max_length: float = 8.0     # [m]
    length_step: float = 0.5    # [m]
    speed_loss: float = 0.1     # accepted share of speed lost to the extra curvature
    curvature_margin: float = 0.05  # share above the lanes' limit; lanes already sit on that limit in bends
    length_cost: float = 0.03   # [1/m] score per metre when no length keeps the speed
    offset_length: float = 3.0  # [m] the car's distance to the old line fades out over this, or `length` if shorter
    behind: float = 1.0         # [m] the old line is kept this far behind the car
    rejoin: float = 4.0         # [m] and closed smoothly behind that, for a car that comes round again


@dataclass
class Reference:
    d: np.ndarray
    v: np.ndarray
    length: float = 0.0         # [m] of the transition part; 0 = a plain line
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


def plan(lanes, old, target_line, s, car_d, config):
    """Shortest transition from `old` (a Reference) at arc length s to lane set line `target_line` whose
    curvature is drivable and costs little speed; if there is none, the best trade of speed and length."""
    base, limits = lanes.base, lanes.limits
    target = Reference(lanes.d[target_line], lanes.v[target_line])
    offset = car_d - base.at(old.d, s)
    ahead = base.ahead(s)
    back = base.length - ahead
    allowed = limits['kappa_max'] * (1.0 + config.curvature_margin)
    closing = back <= config.behind + config.rejoin

    def share(distance):
        kept = 1.0 - smoothstep(ahead / distance)
        kept[closing] = 1.0 - smoothstep((back[closing] - config.behind) / config.rejoin)
        return kept

    best = None
    for length in np.arange(config.min_length, config.max_length + 1e-6, config.length_step):
        # Not clipped to the corridor: a mix of two lines inside it stays inside, and cutting off the
        # car's own offset would put a kink into the line.
        d = target.d + share(length) * (old.d - target.d) + share(min(length, config.offset_length)) * offset
        xy = base.points(d)
        kappa = curvature(xy)
        wanted = share(length) * old.v + (1.0 - share(length)) * target.v
        possible = np.sqrt(limits['a_y'] / np.maximum(np.abs(kappa), 1e-6))
        part = ahead <= length
        ratio = float(np.min(np.minimum(possible, wanted)[part] / wanted[part]))
        over = max(float(np.abs(kappa[part]).max()) / allowed - 1.0, 0.0)
        score = ratio - 10.0 * over - config.length_cost * length
        fits = over == 0.0 and ratio >= 1.0 - config.speed_loss
        if best is None or score > best[0] or fits:
            best = (score, length, d, np.minimum(possible, wanted), kappa, xy)
        if fits:
            break
    _, length, d, cap, kappa, xy = best
    v = limit_speed(cap, kappa, steps(xy), limits['a_y'], limits['a_acc'], limits['a_dec'])
    return Reference(d, v, float(length), float(s))
