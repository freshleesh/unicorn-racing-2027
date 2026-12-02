"""Identification maneuvers, free of ROS."""
import collections
import math

Command = collections.namedtuple('Command', 'speed steer coast', defaults=(False,))

GOTO_MAX_STEER = 0.35
# goto turns only below its speed plus this: braking and steering hard together
# at 5 m/s spins the car
GOTO_BRAKE_MARGIN = 0.5
GOTO_SETTLED_YAW_RATE = 1.0    # [rad/s] arrived only if no longer sliding or spinning


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


class Segment:

    required = ()
    optional = {}

    def __init__(self, spec, wheelbase):
        self.name = spec['name']
        self.kind = spec['type']
        self.wheelbase = wheelbase
        allowed = {'name', 'type', 'car', 'limits', *self.required, *self.optional}
        unknown = sorted(set(spec) - allowed)
        missing = sorted(set(self.required) - set(spec))
        if unknown or missing:
            raise ValueError(f'maneuver "{self.name}" ({self.kind}): unknown {unknown}, '
                             f'missing {missing}')
        for key in (*self.required, *self.optional):
            setattr(self, key, spec.get(key, self.optional.get(key)))
        self.car = spec.get('car', True)
        # per-maneuver caps (speed_max, steer_max), never above the global ones
        self.limits = dict(spec.get('limits') or {})
        if set(self.limits) - {'speed_max', 'steer_max'}:
            raise ValueError(f'maneuver "{self.name}": limits are speed_max and steer_max')

    def duration_s(self):
        """Nominal length [s], or None if only the state ends it."""
        return None

    def done(self, t, state):
        return t >= self.duration_s() - 1e-9


class Hold(Segment):
    required = ('speed', 'duration')

    def duration_s(self):
        return self.duration

    def command(self, t, state):
        return Command(float(self.speed), 0.0)


class SteerSteps(Segment):

    required = ('speed', 'amplitudes', 'step_duration')
    optional = {'lead_in': 2.0}

    def duration_s(self):
        return self.lead_in + self.step_duration * len(self.amplitudes)

    def command(self, t, state):
        if t < self.lead_in:
            return Command(float(self.speed), 0.0)
        i = min(int((t - self.lead_in) / self.step_duration + 1e-9), len(self.amplitudes) - 1)
        return Command(float(self.speed), float(self.amplitudes[i]))


class SpeedSteps(Segment):

    required = ('levels', 'step_duration')

    def duration_s(self):
        return self.step_duration * len(self.levels)

    def command(self, t, state):
        i = min(int(t / self.step_duration + 1e-9), len(self.levels) - 1)
        return Command(float(self.levels[i]), 0.0)


class Coast(Segment):

    required = ('speed', 'accel_duration', 'duration')

    def duration_s(self):
        return self.accel_duration + self.duration

    def command(self, t, state):
        return Command(float(self.speed), 0.0, t >= self.accel_duration)


class RampSteer(Segment):

    required = ('speed', 'angle', 'duration')
    optional = {'lead_in': 1.5}

    def duration_s(self):
        return self.lead_in + self.duration

    def command(self, t, state):
        fraction = min(max((t - self.lead_in) / self.duration, 0.0), 1.0)
        return Command(float(self.speed), float(self.angle) * fraction)


class CircleAccel(Segment):

    required = ('radius', 'speed_from', 'speed_to', 'duration')
    optional = {'gain': 0.15, 'lead_in': 2.0}

    def duration_s(self):
        return self.lead_in + self.duration

    def command(self, t, state):
        fraction = min(max((t - self.lead_in) / self.duration, 0.0), 1.0)
        speed = self.speed_from + (self.speed_to - self.speed_from) * fraction
        steer = math.atan(self.wheelbase / self.radius)
        if abs(state['vx']) > 0.5:
            steer += self.gain * (state['vx'] / self.radius - state['r'])
        return Command(float(speed), float(steer))


class Slalom(Segment):
    required = ('speed', 'amplitude', 'frequency', 'duration')
    optional = {'lead_in': 1.5}

    def duration_s(self):
        return self.lead_in + self.duration

    def command(self, t, state):
        if t < self.lead_in:
            return Command(float(self.speed), 0.0)
        wave = math.sin(2 * math.pi * self.frequency * (t - self.lead_in))
        return Command(float(self.speed), float(self.amplitude * wave))


class BeyondPeak(Segment):

    required = ('speed', 'boost_speed', 'angle', 'period', 'duration')
    optional = {'lead_in': 2.0}

    def duration_s(self):
        return self.lead_in + self.duration

    def command(self, t, state):
        if t < self.lead_in:
            return Command(float(self.speed), 0.0)
        phase = ((t - self.lead_in) % self.period) / self.period
        steer = self.angle if phase < 0.5 else -self.angle
        speed = self.boost_speed if 0.25 <= phase < 0.75 else self.speed
        return Command(float(speed), float(steer))


class GoTo(Segment):

    required = ('x', 'y', 'speed')
    optional = {'tolerance': 1.0, 'timeout': 40.0}

    def command(self, t, state):
        if state['vx'] > self.speed + GOTO_BRAKE_MARGIN:
            return Command(float(self.speed), 0.0)
        dx, dy = self.x - state['x'], self.y - state['y']
        eta = wrap(math.atan2(dy, dx) - state['yaw'])
        if abs(eta) > math.pi / 2:
            steer = math.copysign(GOTO_MAX_STEER, eta)
        else:
            steer = math.atan(2 * self.wheelbase * math.sin(eta)
                              / max(math.hypot(dx, dy), 1.0))
        return Command(float(self.speed),
                       float(min(max(steer, -GOTO_MAX_STEER), GOTO_MAX_STEER)))

    def done(self, t, state):
        near = math.hypot(self.x - state['x'], self.y - state['y']) <= self.tolerance
        settled = state['vx'] <= self.speed + GOTO_BRAKE_MARGIN \
            and abs(state['r']) <= GOTO_SETTLED_YAW_RATE
        return (near and settled) or t >= self.timeout


TYPES = {'hold': Hold, 'steer_steps': SteerSteps, 'speed_steps': SpeedSteps, 'coast': Coast,
         'ramp_steer': RampSteer, 'circle_accel': CircleAccel, 'slalom': Slalom,
         'beyond_peak': BeyondPeak, 'goto': GoTo}


def make_segment(spec, wheelbase):
    if spec.get('type') not in TYPES:
        raise ValueError(f'unknown maneuver type {spec.get("type")!r}: {", ".join(TYPES)}')
    return TYPES[spec['type']](spec, wheelbase)


def build_sequence(config, mode, wheelbase, coast):
    """Return the segments of `config['sequence']` that may run in `mode`."""
    if mode not in ('sim', 'car'):
        raise ValueError(f'mode must be sim or car, not {mode!r}')
    car = config.get('car') or {}
    enabled = set(car.get('enable') or [])
    caps = car.get('per_maneuver') or {}
    out = []
    for spec in config['sequence']:
        segment = make_segment(spec, wheelbase)
        if mode == 'car' and not segment.car and segment.name not in enabled:
            continue
        if segment.kind == 'coast' and not coast:
            continue
        if mode == 'car' and segment.name in caps:
            segment.limits.update(caps[segment.name])
        out.append(segment)
    return out
