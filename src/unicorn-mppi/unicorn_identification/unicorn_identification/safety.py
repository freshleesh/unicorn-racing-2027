"""The maneuver runner's run sequence and minimal safety stops, free of ROS."""
import collections
import math

from unicorn_identification.maneuvers import Command

Limits = collections.namedtuple('Limits', 'speed_max steer_max geofence_radius estimate_timeout')
Estimate = collections.namedtuple('Estimate', 'stamp x y yaw vx r dead_reckoning')
Output = collections.namedtuple('Output', 'command events finished message')

STOP_SECONDS = 2.0
STOP = Command(0.0, 0.0)


class RunnerCore:
    def __init__(self, segments, limits, require_autonomous=False):
        if not segments:
            raise ValueError('no maneuver to run')
        self.segments = segments
        self.limits = limits
        # car mode: the mux must SAY it forwards the autonomous source
        self.require_autonomous = require_autonomous
        self.state = 'waiting'
        self.index = 0
        self.segment_start = 0.0
        self.origin = None
        self.stopped_at = None
        self.released = False

    def _clip(self, command, segment):
        speed_max = min(self.limits.speed_max,
                        segment.limits.get('speed_max', math.inf))
        steer_max = min(self.limits.steer_max,
                        segment.limits.get('steer_max', math.inf))
        return Command(min(max(command.speed, 0.0), speed_max),
                       min(max(command.steer, -steer_max), steer_max),
                       command.coast)

    def _fault(self, now, estimate, autonomous):
        if estimate is None or now - estimate.stamp > self.limits.estimate_timeout:
            return 'state estimate stale'
        if estimate.dead_reckoning:
            return 'state estimate in dead reckoning'
        if self.origin is not None:
            distance = math.hypot(estimate.x - self.origin[0], estimate.y - self.origin[1])
            if distance > self.limits.geofence_radius:
                return f'left the geofence ({distance:.1f} m from the start)'
        if autonomous is False or (self.require_autonomous and autonomous is not True):
            return 'the mux is no longer autonomous: the operator took over'
        return None

    def _event(self, kind, now, segment=None):
        return {'event': kind, 'name': segment.name if segment else '',
                'type': segment.kind if segment else '', 't': now}

    def abort(self, now, reason):
        events = []
        if self.state not in ('aborted', 'done'):
            self.state = 'aborted'
            self.stopped_at = now
            self.reason = reason
            events.append(self._event('abort', now, self.segments[self.index]))
            events[-1]['reason'] = reason
        return Output(STOP, events, False, f'aborted: {reason}')

    def step(self, now, estimate=None, start=False, autonomous=None):
        if self.state in ('done', 'aborted'):
            finished = now - self.stopped_at >= STOP_SECONDS
            return Output(STOP, [], finished, self.state)
        if self.state == 'waiting':
            if not start:
                return Output(STOP, [], False, 'waiting for the start signal')
            fault = self._fault(now, estimate, autonomous)
            if fault:
                return Output(STOP, [], False, f'start refused: {fault}')
            self.state = 'running'
            self.origin = (estimate.x, estimate.y)
            self.segment_start = now
            return Output(STOP, [self._event('start', now, self.segments[0])], False, 'started')
        fault = self._fault(now, estimate, autonomous)
        if fault:
            return self.abort(now, fault)
        events = []
        state = {'x': estimate.x, 'y': estimate.y, 'yaw': estimate.yaw,
                 'vx': estimate.vx, 'r': estimate.r}
        segment = self.segments[self.index]
        while segment.done(now - self.segment_start, state):
            events.append(self._event('end', now, segment))
            if self.index + 1 == len(self.segments):
                self.state = 'done'
                self.stopped_at = now
                events.append(self._event('done', now))
                return Output(STOP, events, False, 'done')
            nominal = segment.duration_s()
            self.segment_start = now if nominal is None else min(
                now, self.segment_start + nominal)
            self.index += 1
            segment = self.segments[self.index]
            events.append(self._event('start', now, segment))
        command = self._clip(segment.command(now - self.segment_start, state), segment)
        if command.coast and not self.released:
            events.append(self._event('release', now, segment))
        self.released = command.coast
        return Output(command, events, False, segment.name)
