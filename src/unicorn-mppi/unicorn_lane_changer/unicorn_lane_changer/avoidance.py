"""Ways around static obstacles: GENTLE, BRAKE, SWERVE to another line, FREE beside the lines, SLOW. No ROS.

Many lane changes are checked at once on the stations ahead of the car; only the chosen one becomes
a closed reference line.
"""
import math
from dataclasses import dataclass

import numpy as np

from unicorn_lane_changer.free_path import FreeSpace, join, offsets, outline, search
from unicorn_lane_changer.geometry import curvature, steps, wrap_angle
from unicorn_lane_changer.transition import S_CURVES, Reference, blend_line, limit_speed, smoothstep

GENTLE, BRAKE, SWERVE, FREE, SLOW = 'GENTLE', 'BRAKE', 'SWERVE', 'FREE', 'SLOW'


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
    min_stop_gap: float = 0.2   # [m] bumper to obstacle at which stopping counts as possible
    urgent: float = 0.4         # [m] room left before the last braking point at which swerving is considered
    slow_speed: float = 2.5     # [m/s] a car without a way around brakes to this while it looks for one
    free_grip: float = 0.7      # share of a_y and of a_dec beside the lines: it brakes and turns at once
    last_grip: float = 1.1      # share of a_y taken as the tyres' limit when it is too late to brake
    free_time: float = 0.1      # [s] that finding a way beside the lines takes; the car drives on meanwhile
    free_margin: float = 0.08   # [m] room beside the lines that is taken without looking on for a lane change
    free_join: float = 2.5      # [m] from the free way back onto a line


@dataclass
class Plan:
    stage: str
    target: int
    reference: Reference
    gap: float = math.inf       # [m] expected on a FREE way; negative = contact
    station: int = -1           # where SLOW has reached its speed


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
        reach = math.hypot(c.front, c.half_width) + 0.05 + max(c.margin, c.brake_margin, c.roomy_margin, c.keep_margin)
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

    def plan(self, obstacles, old, targets, s, car_d, speed, scale=1.0, yaw=None):
        """The first stage that is possible. `old` is what the car drives now and has to be blocked.
        Without `yaw` the car points along `old`."""
        c, limits = self.config, self.lanes.limits
        window = _Window(self.lanes, old, s, car_d, c, self.transition)
        blocked = window.present(old.d)
        clearance = blocked.clearance(obstacles)
        first = float(first_below(clearance, blocked.a, c.keep_margin)[0])
        room = float(first_below(clearance, blocked.a, 0.0)[0])
        room = first if math.isinf(room) else room
        targets, lead = np.asarray(targets), speed * self.transition.lead_time
        old_kappa = np.abs(curvature(self.lanes.base.points(old.d)))
        need = self.stop_room(speed)
        early = room > need + 0.1 * speed

        def beside_lines():
            free = self.free_way(obstacles, old, targets, s, car_d, speed, scale, yaw, first)
            if free and (free.gap >= c.free_margin or not early or speed <= c.slow_speed):
                return free
            return self.slow_line(obstacles, old, s, car_d, scale)

        if not self.passable(obstacles, targets, window, first):
            return beside_lines()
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
        if early and speed > c.slow_speed:
            return self.slow_line(obstacles, old, s, car_d, scale)
        return beside_lines()

    def passable(self, obstacles, targets, window, first):
        """Is there a line on which the car fits past the obstacle at all?"""
        lines = _Lines(window, self.lanes.d[np.ix_(targets, window.index)])
        beside = (lines.a > first - 0.5) & (lines.a < first + self.config.front + 0.5)
        return bool((lines.clearance(obstacles)[:, beside] > self.config.keep_margin).all(axis=1).any())

    def room(self, obstacles, reference, s, car_d, until=math.inf):
        """[m] smallest distance to obstacles and walls on `reference` up to the station `until` ahead."""
        window = _Window(self.lanes, reference, s, car_d, self.config, self.transition)
        line = window.present(reference.d)
        gap = np.where(line.a < until, line.clearance(obstacles), np.inf).min(initial=np.inf)
        return float(min(gap, line.wall_gap(until)[0]))

    def free_way(self, obstacles, old, targets, s, car_d, speed, scale, yaw, first):
        """The widest way past the obstacle that steering and tyres allow, on the lines or not. If the car does
        not fit it is the one with the least contact: the plan's gap is negative then."""
        c, base, limits = self.config, self.lanes.base, self.lanes.limits
        grip, a_dec, sharp = c.free_grip * limits['a_y'], c.free_grip * limits['a_dec'], self.transition.sharp_kappa
        # until the new way arrives the car follows the old line
        lead = speed * (self.transition.lead_time + c.free_time)
        xy = base.points(old.d + car_d - base.at(old.d, s))
        course = np.unwrap(np.arctan2(*(np.roll(xy, -1, axis=0) - np.roll(xy, 1, axis=0)).T[::-1]))
        along = np.append(np.arange(0.0, lead, 0.1), lead)
        window = np.argsort(self._signed(s))
        at = self._signed(s)[window]
        begin = np.column_stack([np.interp(along, at, xy[window, k]) for k in (0, 1)])
        sin, cos = (np.interp(along[[0, -1]], at, f(course)[window]) for f in (np.sin, np.cos))
        turned = 0.0 if yaw is None else wrap_angle(yaw - math.atan2(sin[0], cos[0]))
        start = (*begin[-1], math.atan2(sin[1], cos[1]) + turned * max(1.0 - lead, 0.0))
        bend = float(np.interp(lead, at, curvature(xy)[window]))
        until = first + c.front + 0.8
        space = FreeSpace(self.lanes.field, obstacles, start[:2], c.horizon + 2.0)
        slowest = math.sqrt(grip / sharp)

        def braking(distance):
            v = math.sqrt(max(speed ** 2 - 2.0 * a_dec * distance, slowest ** 2))
            return min(sharp, max(grip / v ** 2, min(1.05 * abs(bend), 1.1 * limits['a_y'] / v ** 2)))

        modes = [(braking, None)]
        if speed > 1.2 * slowest:
            held = min(sharp, c.last_grip * limits['a_y'] / speed ** 2)
            modes.append((lambda _: held, speed))
        found = []
        for allowed, hold in modes:
            path = search(space, base, start, float(np.clip(bend, -sharp, sharp)), allowed, until - lead,
                          outline(c.front, c.rear, c.half_width), c.roomy_margin)
            if path is None:
                continue
            path.xy = np.concatenate([begin[:-1], path.xy])
            target, reference = self._from_path(path, old, targets, s, car_d, scale, hold)
            found.append(Plan(FREE, target, reference, self.room(obstacles, reference, s, car_d, until)))
            if found[0].gap >= c.free_margin:
                break
        return max(found, key=lambda p: p.gap, default=None)

    def _signed(self, s):
        """[m] from station s to every station, negative behind it."""
        ahead = self.lanes.base.ahead(s)
        return np.where(ahead > 0.5 * self.lanes.base.length, ahead - self.lanes.base.length, ahead)

    def _from_path(self, path, old, targets, s, car_d, scale, hold):
        """(line it ends on, closed reference) of a path in the map; `hold` [m/s] keeps the speed on it."""
        c, base, limits = self.config, self.lanes.base, self.lanes.limits
        at, d = offsets(base, path.xy, s)
        end, d_end = at[-1], d[-1]
        slope = (d[-1] - d[-4]) / max(at[-1] - at[-4], 1e-3) if len(d) > 4 else 0.0
        ahead = base.ahead(s)
        back = base.length - ahead
        line = min([0, *[int(i) for i in targets]], key=lambda i: abs(base.at(self.lanes.d[i], s + end) - d_end))
        goal = self.lanes.d[line]
        slope -= (base.at(goal, s + end + 0.1) - base.at(goal, s + end - 0.1)) / 0.2
        out = goal + join(ahead - end, d_end - base.at(goal, s + end), slope, c.free_join)
        out = np.where(ahead <= end, np.interp(ahead, at, d), out)
        # behind the car the old line, so that a car that is a little behind the plan finds one
        behind, rejoin = self.transition.behind, self.transition.rejoin
        near = back <= behind + rejoin
        kept = 1.0 - smoothstep((back[near] - behind) / rejoin)
        before = old.d[near] + (car_d - base.at(old.d, s)) * (1.0 - smoothstep(back[near] / behind))
        out[near] = goal[near] + kept * (before - goal[near])
        for _ in range(2):      # the arcs change their curvature at once, the steering does not
            out = (np.roll(out, 1) + 2.0 * out + np.roll(out, -1)) / 4.0
        xy = base.points(out)
        kappa = np.abs(curvature(xy))
        kappa[near] = 0.0
        part = ahead <= end + c.free_join
        a_y = np.where(part, c.free_grip, self.transition.grip_share) * limits['a_y']
        cap = np.minimum(np.sqrt(a_y / np.maximum(kappa, 1e-6)), scale * self.lanes.v[line])
        if hold is not None:
            cap[ahead <= end] = hold
            kappa[ahead <= end] = 0.0
        v = limit_speed(cap, kappa, steps(xy), limits['a_y'], limits['a_acc'], limits['a_dec'])
        return line, Reference(out, v / scale, float(end + c.free_join), 0.0, float(s))

    def slow_line(self, obstacles, old, s, car_d, scale):
        """`old`, braking to `slow_speed` where the car could still stop from that speed."""
        c, base, limits = self.config, self.lanes.base, self.lanes.limits
        contact = self.conflict(obstacles, old, s, car_d, c.keep_margin)
        ahead = base.ahead(s)
        at = max(contact - self.stop_room(c.slow_speed) - 0.1, 0.0)
        braked = (ahead >= at - 1e-6) & (ahead < base.length / 2.0)
        cap = scale * old.v
        cap[braked] = np.minimum(cap[braked], c.slow_speed)
        xy = base.points(old.d)
        v = limit_speed(cap, np.abs(curvature(xy)), steps(xy), limits['a_y'], limits['a_acc'],
                        c.stop_grip * limits['a_dec'])
        station = int(np.argmin(np.where(braked, ahead, np.inf)))
        return Plan(SLOW, -1, Reference(old.d, v / scale, old.length, old.braking, old.start_s), station=station)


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
