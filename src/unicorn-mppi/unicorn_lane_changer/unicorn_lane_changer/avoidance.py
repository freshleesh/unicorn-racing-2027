"""Ways around static obstacles: GENTLE, BRAKE, SWERVE, then SLOW or STOP. No ROS.

Many lane changes are checked at once on the stations ahead of the car; only the chosen one becomes
a closed reference line.
"""
import math
from dataclasses import dataclass

import numpy as np

from unicorn_lane_changer.geometry import curvature, steps
from unicorn_lane_changer.transition import S_CURVES, Reference, blend_line, limit_speed, smoothstep

GENTLE, BRAKE, SWERVE, SLOW, STOP = 'GENTLE', 'BRAKE', 'SWERVE', 'SLOW', 'STOP'


@dataclass
class AvoidanceConfig:
    front: float = 0.455        # [m] rear axle to front bumper
    rear: float = 0.125         # [m] rear axle to rear bumper
    half_width: float = 0.122   # [m]
    margin: float = 0.10        # [m] car outline to obstacle in a new plan
    brake_margin: float = 0.14  # [m] the same for the short turn after braking, which is followed less exactly
    roomy_margin: float = 0.16  # [m] preferred to a narrower pass; tracking errors reach 0.14 m
    keep_margin: float = 0.04   # [m] a plan is replaced below this; smaller, so that noise does not replace it
    committed: float = 1.0      # [m] nearer than this only a contact counts: the plan is being carried out
    wall_margin: float = 0.03   # [m] car outline to wall; the outer lanes keep 0.03 to 0.05 at walls that stick out
    swerve_wall_margin: float = 0.02    # [m]
    horizon: float = 5.0        # [m] obstacles farther ahead are ignored; obstacle_node sees false ones beyond that.
                                # Too short to change lanes above 4 m/s.
    clear_beyond: float = 3.0   # [m] a lane must be free this far behind the first obstacle
    gentle_max_length: float = 6.0      # [m]
    gentle_grip: float = 0.6    # share of the a_y of the raceline
    sharp_max_length: float = 3.0       # [m] longest turn after braking in the shape of a swerve
    swerve_min_length: float = 0.8      # [m]
    swerve_max_length: float = 6.0      # [m] to a lane far aside the car gets out of the way sooner
    swerve_min_speed: float = 0.5       # [m/s]
    swerve_grip: float = 0.9    # share of the a_y of the raceline
    stop_grip: float = 0.9      # share of its a_dec
    stop_gap: float = 0.35      # [m] bumper to obstacle at rest
    min_stop_gap: float = 0.2   # [m] stopping counts as possible down to this
    urgent: float = 0.4         # [m] room left before the last braking point at which swerving is considered
    stop_speed: float = 2.0     # [m/s] slower than this stopping takes less room than the hardest turn
    slow_speed: float = 2.5     # [m/s] a car without a way around brakes to this while it looks for one
    last_grip: float = 1.1      # share of the a_y of the raceline taken as the tyres' limit in the last way out
    last_gap: float = 0.08      # [m] the last way out can wait while it still passes with this much


@dataclass
class Plan:
    stage: str
    target: int
    reference: Reference
    gap: float = math.inf       # [m] expected on the last way out; may be less than any margin
    station: int = -1           # where SLOW and STOP have reached their speed


class _Window:
    """Stations ahead of the car; candidates are rows, stations columns. The outer columns are for differences."""

    def __init__(self, lanes, old, s, car_d, config, transition):
        base = lanes.base
        self.lanes, self.old, self.config, self.transition = lanes, old, config, transition
        first = int(np.argmin(base.ahead(s)))
        count = min(int((config.horizon + 2.0) / (base.length / base.n)), base.n - 4)
        self.index = (first + np.arange(-1, count + 1)) % base.n
        self.a = base.ahead(s)[self.index]
        self.a[0] -= base.length
        self.offset = car_d - base.at(old.d, s)

    def lines(self, targets, starts, lengths, shape):
        a, old = self.a[None, :], self.old.d[self.index][None, :]
        share = 1.0 - shape((a - starts[:, None]) / lengths[:, None])
        reach = np.minimum(starts + lengths, self.transition.offset_length)
        fade = 1.0 - smoothstep(a / reach[:, None])
        d = self.lanes.d[np.ix_(targets, self.index)]
        return _Lines(self, d + share * (old - d) + fade * self.offset)

    def present(self, d):
        fade = 1.0 - smoothstep(self.a / self.transition.offset_length)
        return _Lines(self, (d[self.index] + fade * self.offset)[None, :])


class _Lines:
    def __init__(self, window, d):
        base, i = window.lanes.base, window.index
        x = base.xy[i, 0] + d * base.normal[i, 0]
        y = base.xy[i, 1] + d * base.normal[i, 1]
        x1, y1 = (x[:, 2:] - x[:, :-2]) / 2.0, (y[:, 2:] - y[:, :-2]) / 2.0
        x2, y2 = x[:, 2:] - 2.0 * x[:, 1:-1] + x[:, :-2], y[:, 2:] - 2.0 * y[:, 1:-1] + y[:, :-2]
        step = np.hypot(x1, y1)
        self.kappa = np.abs(x1 * y2 - y1 * x2) / step ** 3
        self.ds, self.cos, self.sin = step, x1 / step, y1 / step
        self.x, self.y, self.d = x[:, 1:-1], y[:, 1:-1], d[:, 1:-1]
        self.a, self.index, self.window = window.a[1:-1], i[1:-1], window

    def clearance(self, obstacles):
        """[m] car outline to the closest obstacle (x, y, radius) at every station; negative = contact."""
        c, out = self.window.config, np.full(self.x.shape, np.inf)
        base, low, high = self.window.lanes.base, self.d.min(axis=0), self.d.max(axis=0)
        xy, normal = base.xy[self.index], base.normal[self.index]
        # farther away than any distance the planner asks for it stays inf
        reach = math.hypot(c.front, c.half_width) + 0.05 + max(c.margin, c.brake_margin, c.roomy_margin, c.keep_margin,
                                                               c.stop_gap)
        for ox, oy, radius in obstacles:
            rel = np.array([ox, oy]) - xy
            foot = np.clip((rel * normal).sum(axis=1), low, high)
            near = np.flatnonzero(np.hypot(*(rel - foot[:, None] * normal).T) < reach + radius)
            if not len(near):
                continue
            cos, sin = self.cos[:, near], self.sin[:, near]
            rx, ry = ox - self.x[:, near], oy - self.y[:, near]
            along, side = rx * cos + ry * sin, np.abs(ry * cos - rx * sin)
            gap = np.hypot(np.maximum(np.maximum(along - c.front, -c.rear - along), 0.0),
                           np.maximum(side - c.half_width, 0.0)) - radius
            out[:, near] = np.minimum(out[:, near], gap)
        return out

    def wall_gap(self, until):
        """[m] smallest distance of the car outline to the walls before the station `until`, per line."""
        c = self.window.config
        # where the car stands now cannot be changed any more
        use = (self.a > 0.3) & (self.a < until)
        x, y, cos, sin = (v[:, use] for v in (self.x, self.y, self.cos, self.sin))
        points = [np.stack([x + a * cos - b * sin, y + a * sin + b * cos], axis=-1)
                  for a in (c.front, c.front / 2.0, -c.rear) for b in (-c.half_width, c.half_width)]
        return self.window.lanes.field(np.array(points)).min(axis=(0, 2), initial=np.inf)

    def entry_speed(self, starts, lengths, a_y, a_dec, usual):
        """(highest speed at the car, lowest speed in the turn, share of the old line's speed kept in it),
        all braking done before the turn."""
        possible = np.sqrt(a_y / np.maximum(self.kappa, 1e-6))
        end = (starts + lengths)[:, None]
        turn = (self.a >= starts[:, None]) & (self.a <= end)
        lowest = np.where(turn, possible, np.inf).min(axis=1)
        kept = np.where(turn, possible / np.maximum(usual[self.index], 0.1), np.inf).min(axis=1)
        part = self.a <= end
        entry = np.full(len(starts), np.inf)
        for j in range(int(part.any(axis=0).sum()) - 1, -1, -1):
            here = np.where(turn[:, j], lowest, possible[:, j])
            use = np.minimum(entry, here) ** 2 * self.kappa[:, j] / a_y
            grip = np.sqrt(np.maximum(1.0 - use ** 2, 0.0))
            new = np.minimum(here, np.sqrt(entry ** 2 + 2.0 * a_dec * grip * self.ds[:, j]))
            entry = np.where(part[:, j], new, entry)
        return entry, lowest, kept


def first_below(clearance, a, limit):
    """[m] distance to the first station with less clearance than `limit`, per line; inf if there is none."""
    hit = clearance < limit
    return np.where(hit.any(axis=1), a[np.argmax(hit, axis=1)], np.inf)


class Planner:
    def __init__(self, lanes, config, transition):
        self.lanes, self.config, self.transition = lanes, config, transition

    def ahead(self, obstacles, s, car_d):
        """Obstacles that can matter: from beside the car to the horizon, and near enough to a lane."""
        if not len(obstacles):
            return []
        lanes, base = self.lanes, self.lanes.base
        all_ = np.asarray(obstacles, float)
        rel = all_[:, None, :2] - base.xy
        across, along = (rel * base.normal).sum(axis=2), (rel * base.tangent).sum(axis=2)
        inside = (across > -lanes.wall_right - 0.2) & (across < lanes.wall_left + 0.2) & (np.abs(along) < 0.3)
        distance = np.hypot(rel[..., 0], rel[..., 1])
        distance[~inside & inside.any(axis=1)[:, None]] = np.inf
        i, k = distance.argmin(axis=1), np.arange(len(all_))
        gap = (base.s[i] + along[k, i] - s) % base.length
        beside = 0.8 + all_[:, 2]       # [m] half a car turned across, its margin, and the lanes shifting
        reachable = (across[k, i] > lanes.lower[i] - beside) & (across[k, i] < lanes.upper[i] + beside)
        use = reachable & ((gap < self.config.horizon) | (gap > base.length - 1.0))
        return [tuple(o) for o in all_[use].tolist()]

    def conflict(self, obstacles, reference, s, car_d, margin):
        """[m] the car can still drive on `reference` before it comes closer than `margin`; inf = free."""
        if not obstacles:
            return math.inf
        window = _Window(self.lanes, reference, s, car_d, self.config, self.transition)
        line = window.present(reference.d)
        return float(first_below(line.clearance(obstacles), line.a, margin)[0])

    def stop_room(self, speed):
        a_dec = self.config.stop_grip * self.lanes.limits['a_dec']
        return speed * self.transition.lead_time + speed ** 2 / (2.0 * a_dec) + self.config.min_stop_gap

    def plan(self, obstacles, old, targets, s, car_d, speed, scale=1.0):
        """The first stage that is possible. `old` is what the car drives now and has to be blocked."""
        c, limits = self.config, self.lanes.limits
        window = _Window(self.lanes, old, s, car_d, c, self.transition)
        blocked = window.present(old.d)
        clearance = blocked.clearance(obstacles)
        first = float(first_below(clearance, blocked.a, c.keep_margin)[0])
        room = float(first_below(clearance, blocked.a, 0.0)[0])
        room = first if math.isinf(room) else room
        targets, lead = np.asarray(targets), speed * self.transition.lead_time
        old_kappa = np.abs(curvature(self.lanes.base.points(old.d)))
        make = lambda *a, **k: blend_line(self.lanes, old, *a, s, car_d, self.transition, scale, **k)  # noqa: E731

        def choose(starts, lengths, shape, a_y, allowed, wall, enough, margin=c.margin):
            """Rows of (target, start, length) that are drivable and free, best first."""
            t, b, n = (g.ravel() for g in np.meshgrid(targets, starts, lengths, indexing='ij'))
            # a turn that has hardly begun at the obstacle cannot clear it
            begun = b + 0.25 * n < first + c.front
            t, b, n = t[begun], b[begun], n[begun]
            if not len(t):
                return []
            lines = window.lines(t, b, n, shape)
            entry, lowest, kept = lines.entry_speed(
                b, n, a_y, self.transition.grip_share * limits['a_dec'], np.minimum(scale * old.v, speed))
            in_turn = (lines.a >= b[:, None] - 0.3) & (lines.a <= (b + n)[:, None] + 0.3)
            may = np.maximum(allowed, np.maximum(self.lanes.kappa[np.ix_(t, lines.index)], old_kappa[lines.index]))
            drivable = np.flatnonzero((~in_turn | (lines.kappa <= may)).all(axis=1) & (entry >= speed) & (kept >= enough))
            if not len(drivable):
                return []
            # the outlines are the expensive part
            t, b, n, lowest = t[drivable], b[drivable], n[drivable], lowest[drivable]
            lines = window.lines(t, b, n, shape)
            clearance = lines.clearance(obstacles)
            behind = first + c.front + c.clear_beyond
            free = first_below(clearance, lines.a, margin)
            tight = first_below(clearance, lines.a, c.roomy_margin) < behind
            ok = (free > behind) & (lines.wall_gap(behind) >= wall)
            k = int(np.argmin(np.abs(lines.a - first)))
            side = np.abs(lines.d[:, k] - blocked.d[0, k])
            gap = np.minimum(np.where(lines.a < behind, clearance, np.inf).min(axis=1), c.roomy_margin)
            if shape is not smoothstep:     # every centimetre counts, however far aside the lane is
                side = -gap
            # free to the horizon, then with room, then the least sideways, then the fastest, then the longest turn
            order = np.lexsort((-n, -np.minimum(np.round(lowest, 1), 20.0), np.round(side, 2), tight, np.isfinite(free)))
            return [(int(t[i]), float(b[i]), float(n[i]), bool(tight[i]), float(gap[i])) for i in order if ok[i]]

        a_y = self.transition.grip_share * limits['a_y']
        allowed = self.transition.kappa_max
        longest = np.arange(self.transition.length, c.gentle_max_length + 1e-6, 0.5)
        starts = lead + np.arange(0.0, min(self.transition.max_braking, max(first, 0.0)) + 1e-6, 0.4)
        # From the car on, or later where a bend would make an early turn slow. The length matters more than
        # the turn speed, which is high enough anyway.
        for start in ([lead], starts[1:]):
            found = choose(start, longest, smoothstep, c.gentle_grip * limits['a_y'], allowed, c.wall_margin, 0.95)
            if found:
                target, tight = found[0][0], found[0][3]
                _, start, length = max((f for f in found if f[0] == target and f[3] == tight),
                                          key=lambda f: (f[2], -f[1]))[:3]
                return Plan(GENTLE, target, make(target, start, length))
        braking = lead + np.arange(0.0, min(self.transition.max_braking, max(first, 0.0)) + 1e-6, 0.3)
        sharp, short = self.transition.sharp_kappa, self.transition.sharp_length
        # The gentle shape first. The others get as far aside in less length, which matters only for short turns.
        for shape, last, every in ((smoothstep, c.gentle_max_length, 1), *((f, c.sharp_max_length, 2) for f in S_CURVES)):
            found = choose(braking[::every], np.arange(short, last + 1e-6, 0.5), shape, a_y, sharp, c.wall_margin, 0.0,
                           c.brake_margin)
            if found:
                return Plan(BRAKE, found[0][0], make(*found[0][:3], shape=shape))

        need = self.stop_room(speed)
        if room < need + c.urgent and speed > c.swerve_min_speed:
            lengths = np.arange(c.swerve_min_length, c.swerve_max_length + 1e-6, 0.2)

            def swerve(start, margin=c.margin):
                """(target, start, length, .., clearance, shape) of the widest pass, or None."""
                rows = [(*f[0], shape) for shape in S_CURVES for f in [choose(
                    [start], lengths, shape, c.swerve_grip * limits['a_y'], self.transition.sharp_kappa, c.swerve_wall_margin,
                    1.0, margin)] if f]
                return max(rows, key=lambda f: f[4], default=None)

            # when it is this or a collision, a narrow pass is better
            now = swerve(lead) or (swerve(lead, c.keep_margin) if room < need else None)
            # stopping is possible: swerve only if it would still work with less room than stopping needs
            if now and (room < need or swerve(lead + max(room - need, 0.0) + 0.05)):
                return Plan(SWERVE, now[0], make(*now[:3], shape=now[5], grip_share=c.swerve_grip, hold=speed))
        if speed > c.stop_speed and self.passable(obstacles, targets, window, first):
            later = lead + 0.1 * speed + 0.05       # [m] where a turn planned next time would start
            now, then = (self.last_way_out(obstacles, targets, window, blocked, first, speed, start)
                         for start in (lead, later))
            wait = then and (now is None or then[0] >= min(now[0], c.last_gap))
            # with contact expected either way, turn only when it is too late to stop
            if now and not wait and (now[0] >= 0.0 or room < need):
                gap, target, length, shape, grip = now
                return Plan(SWERVE, target, make(target, lead, length, shape=shape, grip_share=grip, hold=speed), gap)
            if wait or speed > 1.05 * c.slow_speed:
                return self.brake_line(SLOW, obstacles, old, s, car_d, scale)
        return self.brake_line(STOP, obstacles, old, s, car_d, scale)

    def passable(self, obstacles, targets, window, first):
        """Is there a line on which the car fits past the obstacle at all?"""
        lines = _Lines(window, self.lanes.d[np.ix_(targets, window.index)])
        beside = (lines.a > first - 0.5) & (lines.a < first + self.config.front + 0.5)
        return bool((lines.clearance(obstacles)[:, beside] > 0.0).all(axis=1).any())

    def last_way_out(self, obstacles, targets, window, blocked, first, speed, start):
        """(expected gap, target, length, shape, grip share) of the widest pass at full speed, whatever the margins.
        A turn that asks for more than steering and tyres have gets the car aside by that much less."""
        c, a_y = self.config, self.lanes.limits['a_y']
        limit = min(self.transition.sharp_kappa, c.last_grip * a_y / speed ** 2)
        behind = first + c.front + 1.0
        found = []
        for shape in S_CURVES:
            t, n = (g.ravel() for g in np.meshgrid(targets, np.arange(c.swerve_min_length, c.swerve_max_length, 0.3)))
            begun = start + 0.25 * n < first + c.front
            t, n = t[begun], n[begun]
            if not len(t):
                continue
            lines = window.lines(t, np.full(len(t), start), n, shape)
            turn = (lines.a >= start) & (lines.a <= (start + n)[:, None])
            kappa = np.where(turn, lines.kappa, 0.0).max(axis=1)
            beside = (lines.a >= first) & (lines.a <= first + c.front)
            aside = np.abs(lines.d - blocked.d)[:, beside].max(axis=1, initial=0.0)
            clearance = np.where(lines.a < behind, lines.clearance(obstacles), np.inf).min(axis=1)
            gap = np.minimum(np.minimum(clearance, lines.wall_gap(behind)), c.roomy_margin)
            gap = gap - aside * (1.0 - np.minimum(limit / np.maximum(kappa, 1e-6), 1.0))
            gap[kappa > 1.1 * limit] = -np.inf
            i = int(np.argmax(gap))
            if math.isinf(gap[i]):
                continue
            grip = max(c.last_grip, 1.05 * float(kappa[i]) * speed ** 2 / a_y)    # the line must not brake in the turn
            found.append((float(gap[i]), int(t[i]), float(n[i]), shape, grip))
        return max(found, key=lambda f: f[0], default=None)

    def brake_line(self, stage, obstacles, old, s, car_d, scale):
        """`old` with speed 0 from the last station that keeps the stop gap (STOP), or with `slow_speed` from
        where the car can still stop from that speed (SLOW)."""
        c, base, limits = self.config, self.lanes.base, self.lanes.limits
        window = _Window(self.lanes, old, s, car_d, c, self.transition)
        line = window.present(old.d)
        near = line.clearance(obstacles)
        contact = float(first_below(near, line.a, c.keep_margin)[0])
        # only the approach to the obstacle that is in the way, not one the car is passing
        k = int(np.searchsorted(line.a, contact))
        while k > 0 and near[0, k - 1] < c.stop_gap and line.a[k - 1] > contact - c.stop_gap - 0.2:
            k -= 1
        ahead = base.ahead(s)
        cap = scale * old.v
        at, lowest = line.a[min(k, len(line.a) - 1)], 0.0
        if stage == SLOW:
            at, lowest = max(contact - self.stop_room(c.slow_speed) - 0.1, 0.0), c.slow_speed
        braked = (ahead >= at - 1e-6) & (ahead < base.length / 2.0)
        cap[braked] = np.minimum(cap[braked], lowest)
        xy = base.points(old.d)
        v = limit_speed(cap, np.abs(curvature(xy)), steps(xy), limits['a_y'], limits['a_acc'],
                        c.stop_grip * limits['a_dec'])
        station = int(np.argmin(np.where(braked, ahead, np.inf)))
        return Plan(stage, -1, Reference(old.d, v / scale, old.length, old.braking, old.start_s), station=station)


class ObstacleMemory:
    """Detections (x, y) or (x, y, radius) in, obstacles that were seen often enough out."""

    def __init__(self, radius=0.15, confirm=2, forget=1.0, gate=0.4, surface_offset=0.0):
        self.radius = radius
        self.confirm = confirm      # messages in a row
        self.forget = forget        # [s] without a sighting
        self.gate = gate            # [m]
        self.surface_offset = surface_offset    # [m] a scanner reports the near side, not the centre
        self.tracks = []            # [x, y, hits, last seen, radius]

    def update(self, points, t, car):
        for p in points:
            x, y = float(p[0]), float(p[1])
            if not math.isfinite(x + y):
                continue
            radius = float(p[2]) if len(p) > 2 else self.radius
            distance = math.hypot(x - car[0], y - car[1])
            if distance > 0.1:
                x += self.surface_offset * (x - car[0]) / distance
                y += self.surface_offset * (y - car[1]) / distance
            near = min(self.tracks, key=lambda k: math.hypot(k[0] - x, k[1] - y), default=None)
            if near is None or math.hypot(near[0] - x, near[1] - y) > self.gate:
                self.tracks.append([x, y, 1, t, radius])
            elif near[3] < t:
                near[0] += 0.3 * (x - near[0])
                near[1] += 0.3 * (y - near[1])
                near[2] += 1
                near[3] = t
                near[4] = radius
        self.tracks = [k for k in self.tracks if k[3] == t or k[2] >= self.confirm]

    def obstacles(self, t, car):
        """`car` is (x, y, yaw). One beside or behind the car is out of the scanner's sight and is kept."""
        def passing(k):
            dx, dy = k[0] - car[0], k[1] - car[1]
            return dx * math.cos(car[2]) + dy * math.sin(car[2]) < 0.5 and math.hypot(dx, dy) < 2.0
        self.tracks = [k for k in self.tracks if t - k[3] <= self.forget or (k[2] >= self.confirm and passing(k))]
        return [(k[0], k[1], k[4]) for k in self.tracks if k[2] >= self.confirm]
