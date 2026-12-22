"""Reference line that leaves one line at the car and joins another one, in offsets from the base line."""
import math
from dataclasses import dataclass

import numpy as np

from unicorn_lane_changer.geometry import curvature, steps


STEERING_KAPPA = 1.21   # [1/m] 0.38 rad (cmd_gate.yaml) at 0.33 m wheelbase


@dataclass
class TransitionConfig:
    """`length` is for changing to a lane, the `recovery_` values for going back to the raceline."""
    length: float = 2.5         # [m] fixed; made longer only where the steering could not follow
    max_length: float = 5.0     # [m]
    kappa_max: float = 1.0      # [1/m] 0.38 rad of steering give 1.2; the rest is for the controller
    steering_use: float = 1.2   # share of STEERING_KAPPA for BRAKE and SWERVE; above 1 trusts the car to turn tighter
    lead_time: float = 0.12     # [s] the turn starts this far ahead: the steering cannot follow one that starts at the car
    max_braking: float = 5.0    # [m] driven on the old line first when the car is too fast for the turn
    grip_share: float = 0.95    # of the a_y and a_dec of the raceline used while changing lines
    recovery_min_length: float = 4.0    # [m]
    recovery_max_length: float = 8.0    # [m]
    recovery_speed_loss: float = 0.1    # accepted share of speed lost to the extra curvature
    recovery_curvature_margin: float = 0.05  # share above the lanes' limit; lanes sit on it in bends
    recovery_length_cost: float = 0.03  # [1/m] score per metre when no length keeps the speed
    length_step: float = 0.5    # [m]
    offset_length: float = 3.0  # [m] the car's distance to the old line fades out over this at most
    behind: float = 1.0         # [m] the old line is kept this far behind the car
    rejoin: float = 4.0         # [m] and closed smoothly behind that, for a car that comes round again

    @property
    def sharp_kappa(self):
        return self.steering_use * STEERING_KAPPA

    @property
    def sharp_length(self):
        """[m] shortest turn worth trying: 0.25 m aside with full curvature one way, then the other."""
        return 2.0 * math.sqrt(0.25 / self.sharp_kappa)


@dataclass
class Reference:
    d: np.ndarray
    v: np.ndarray
    length: float = 0.0         # [m] of the transition part, braking included; 0 = a plain line
    braking: float = 0.0        # [m] of it on the old line, lead distance included
    start_s: float = 0.0


def smoothstep(u):
    u = np.clip(u, 0.0, 1.0)
    return u ** 3 * (10.0 - 15.0 * u + 6.0 * u ** 2)


def _s_curve(split):
    """A step from constant curvature one way until `split`, then the other way, as weak as the rest of the
    length allows. The curvature ramps up and down because the steering is not instant."""
    u = np.linspace(0.0, 1.0, 201)
    r = 0.2 * min(split, 1.0 - split)
    bend = np.interp(u, [0.0, r, split - r, split + r, 1.0 - r, 1.0], [0.0, 1.0, 1.0, -1.0, -1.0, 0.0])
    # both parts must turn the car by the same angle
    bend[bend < 0.0] *= bend[bend > 0.0].sum() / -bend[bend < 0.0].sum()
    step = lambda y: np.concatenate([[0.0], np.cumsum(y[1:] + y[:-1])])  # noqa: E731
    f = step(step(bend))
    f /= f[-1]
    return lambda x: np.interp(x, u, f)


# The second one gets out of the way sooner and turns back gently, for a bend that needs the grip already.
S_CURVES = (_s_curve(0.5), _s_curve(0.3))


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

    def __init__(self, lanes, old, target_line, s, car_d, config, scale, shape=smoothstep, grip_share=None, hold=None):
        self.lanes, self.old, self.config, self.scale, self.start_s = lanes, old, config, scale, float(s)
        self.target = Reference(lanes.d[target_line], lanes.v[target_line])
        # where one of the two lines itself bends more than a change may, the change may as well
        self.own_kappa = np.maximum(lanes.kappa[target_line], np.abs(curvature(lanes.base.points(old.d))))
        self.shape, self.grip_share, self.hold = shape, grip_share or config.grip_share, hold
        self.offset = car_d - lanes.base.at(old.d, s)
        self.ahead = lanes.base.ahead(s)
        self.back = lanes.base.length - self.ahead
        self.order = np.argsort(self.ahead)

    def _share(self, start, distance, shape=smoothstep):
        c = self.config
        kept = 1.0 - shape((self.ahead - start) / distance)
        closing = self.back <= c.behind + c.rejoin
        kept[closing] = 1.0 - smoothstep((self.back[closing] - c.behind) / c.rejoin)
        return kept

    def make(self, braking, length):
        """(function that makes the line, highest speed at the car from which it can be driven, 
        function of a curvature limit that gives the excess over it, share of speed kept)

        Speeds are those of the car; the line gets them divided by the speed scale of the controller. All
        braking for the turn is done before it: braking and turning together make the rear slide."""
        c, limits, scale = self.config, self.lanes.limits, self.scale
        share = self._share(braking, length, self.shape)
        # Not clipped to the corridor: a mix of two lines inside it stays inside, and cutting off the
        # car's own offset would put a kink into the line.
        fade = self._share(0.0, min(braking + length, c.offset_length))
        d = self.target.d + share * (self.old.d - self.target.d) + fade * self.offset
        xy = self.lanes.base.points(d)
        kappa, ds = np.abs(curvature(xy)), steps(xy)
        # Never driven (the reference is replaced before the car is back), so it must not slow the car either.
        kappa[self.back <= c.behind + c.rejoin] = 0.0
        a_y, a_dec = self.grip_share * limits['a_y'], c.grip_share * limits['a_dec']
        possible = np.sqrt(a_y / np.maximum(kappa, 1e-6))
        turn = self.order[(self.ahead[self.order] >= braking) & (self.ahead[self.order] <= braking + length)]
        possible[turn] = np.minimum.accumulate(possible[turn][::-1])[::-1]

        part = self.order[self.ahead[self.order] <= braking + length]
        entry = np.inf
        for i in part[::-1]:
            used = min(entry, possible[i]) ** 2 * kappa[i] / a_y
            entry = min(possible[i], np.sqrt(entry ** 2 + 2.0 * a_dec * np.sqrt(max(0.0, 1.0 - used ** 2)) * ds[i]))
        wanted = scale * (share * self.old.v + (1.0 - share) * self.target.v)
        if self.hold is not None:
            wanted[part] = self.hold
        kept = float(np.min(np.minimum(possible, wanted)[part] / wanted[part]))

        def over(allowed):
            return float(np.max(kappa[part] - np.maximum(allowed, self.own_kappa[part])))

        def line():
            v = limit_speed(np.minimum(possible, wanted), kappa, ds, a_y, limits['a_acc'], a_dec) / scale
            return Reference(d, v, float(braking + length), float(braking), self.start_s)
        return (line, float(entry), over, kept)


def blend_line(lanes, old, target_line, braking, length, s, car_d, config, scale=1.0, shape=smoothstep,
               grip_share=None, hold=None):
    """The line of one given change. `hold` [m/s] keeps that speed through the turn instead of the lines' own."""
    return _Blend(lanes, old, target_line, s, car_d, config, scale, shape, grip_share, hold).make(braking, length)[0]()


def _lengths(first, last, step):
    return np.arange(first, max(first, last) + 1e-6, step)


def _braking(speed, config):
    return speed * config.lead_time + np.arange(0.0, config.max_braking + 1e-6, 0.25)


def plan_change(lanes, old, target_line, s, car_d, speed, config, scale=1.0):
    """To a lane: `config.length`, after as much braking on the old line as the speed of the car needs."""
    blend = _Blend(lanes, old, target_line, s, car_d, config, scale)
    best = None
    for length in _lengths(config.length, config.max_length, config.length_step):
        for braking in _braking(speed, config):
            line, entry, excess, _ = blend.make(braking, length)
            over, too_fast = max(excess(config.kappa_max), 0.0), max(speed - entry, 0.0)
            if best is None or (over, too_fast) < best[0]:
                best = ((over, too_fast), line)
            if over > 0.0 or too_fast == 0.0:
                break
        if over == 0.0:
            break
    return best[1]()


def plan_recovery(lanes, old, target_line, s, car_d, speed, config, scale=1.0):
    """To the raceline: the shortest length whose curvature is drivable and costs little speed,
    after the braking it needs; if there is none, the best trade of speed and length."""
    blend = _Blend(lanes, old, target_line, s, car_d, config, scale)
    allowed = lanes.limits['kappa_max'] * (1.0 + config.recovery_curvature_margin)
    best = None
    for length in _lengths(config.recovery_min_length, config.recovery_max_length, config.length_step):
        for braking in _braking(speed, config):
            line, entry, excess, kept = blend.make(braking, length)
            too_fast = max(speed - entry, 0.0)
            if too_fast == 0.0:
                break
        over = max(excess(allowed) / allowed, 0.0)
        score = kept - 10.0 * over - too_fast - config.recovery_length_cost * (braking + length)
        fits = over == 0.0 and too_fast == 0.0 and kept >= 1.0 - config.recovery_speed_loss
        if best is None or score > best[0] or fits:
            best = (score, line)
        if fits:
            break
    return best[1]()
