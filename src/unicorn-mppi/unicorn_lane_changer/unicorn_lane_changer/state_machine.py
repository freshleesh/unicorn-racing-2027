"""GB_TRACK, TRANSITION, LANE_1..N, RECOVERY, SLOW and STOP. No ROS: requests, obstacles and the car's offset in,
reference out.

A request is a line number: 0 the global raceline, 1..N a lane. The requested line is `home`: avoid()
leaves it for an obstacle and goes back to it.
"""
import math

from unicorn_lane_changer.avoidance import SLOW, STOP, SWERVE, AvoidanceConfig, Planner
from unicorn_lane_changer.transition import Reference, TransitionConfig, plan_change, plan_recovery

GB_TRACK, TRANSITION, RECOVERY = 'GB_TRACK', 'TRANSITION', 'RECOVERY'
GLOBAL_LINE = 0


def lane_state(lane):
    return f'LANE_{lane}'


class LaneStateMachine:
    def __init__(self, lanes, config=None, arrive_error=0.15, avoidance=None):
        self.lanes = lanes
        self.config = config or TransitionConfig()
        self.arrive_error = arrive_error
        self.state = GB_TRACK
        self.target = GLOBAL_LINE
        self.current_lane = 0
        self.reference = self._line(GLOBAL_LINE)
        self.revision = 1           # changes with every new reference
        self.s = self.d = None
        self.travelled = 0.0
        self.home = GLOBAL_LINE
        self.planner = Planner(lanes, avoidance or AvoidanceConfig(), self.config)
        self.maneuver = ''          # stage of the last avoidance, '' when there is none
        self.held = None            # (reference, state) that go on when SLOW or STOP ends
        self.braked = -1            # station from which SLOW or STOP has its speed
        self.margin = self.planner.config.keep_margin       # [m] below it the present plan is replaced
        self.obstacles = []

    def _line(self, number):
        return Reference(self.lanes.d[number], self.lanes.v[number])

    def _set_reference(self, reference):
        self.reference = reference
        self.revision += 1

    @property
    def moving(self):
        return self.state in (TRANSITION, RECOVERY)

    @property
    def error(self):
        """[m] The car's offset from the target line, + left."""
        return None if self.s is None else self.d - self.lanes.base.at(self.lanes.d[self.target], self.s)

    def request(self, line, speed=0.0, scale=1.0):
        """(accepted, reason). `speed` [m/s] of the car decides how much it has to brake before the turn,
        `scale` is what the controller multiplies the speed of a line with."""
        if not GLOBAL_LINE <= line <= self.lanes.count:
            return False, f'no line {line} (0 = global raceline, 1..{self.lanes.count})'
        if self.s is None:
            return False, 'no car position yet'
        if line == self.target:
            self.home = line
            return False, f'already {self.state}'
        new = self._way_to(line, speed, scale)
        if self._blocked(new) or self._blocked(self._line(line), from_line=True):
            return False, f'an obstacle is on line {line} or on the way to it'
        self._change(line, new, RECOVERY if line == GLOBAL_LINE else TRANSITION)
        self.home, self.maneuver = line, ''
        return True, (f'{self.state} over {new.length - new.braking:.1f} m'
                      + (f' after {new.braking:.1f} m on the old line' if new.braking else ''))

    def _way_to(self, line, speed, scale):
        plan = plan_recovery if line == GLOBAL_LINE else plan_change
        return plan(self.lanes, self.driven, line, self.s, self.d, speed, self.config, scale)

    def _change(self, line, reference, state):
        self._set_reference(reference)
        self.target, self.state = line, state
        self.travelled, self.held = 0.0, None
        self.margin = self.planner.config.keep_margin

    @property
    def driven(self):
        """The reference without the stop that may be on it."""
        return self.held[0] if self.held else self.reference

    def _blocked(self, reference, from_line=False):
        d = self.lanes.base.at(reference.d, self.s) if from_line else self.d
        margin = self.planner.config.margin
        return math.isfinite(self.planner.conflict(self.obstacles, reference, self.s, d, margin))

    def set_obstacles(self, obstacles):
        """(x, y, radius) in the map frame."""
        self.obstacles = [] if self.s is None else self.planner.ahead(obstacles, self.s, self.d)

    def avoid(self, speed, scale=1.0):
        """Replaces a blocked reference and ends a finished avoidance; returns what it did, or None."""
        if self.s is None:
            return None
        planner = self.planner
        way = planner.conflict(self.obstacles, self.driven, self.s, self.d, self.margin)
        if way < planner.config.committed:
            way = planner.conflict(self.obstacles, self.driven, self.s, self.d, min(self.margin, 0.0))
        if math.isinf(way):
            if self.held:
                reference, state = self.held
                self.state, self.held, self.maneuver = state, None, ''
                self._set_reference(reference)
                return f'{state}: the way is free again'
            if self.moving or self.target == self.home or self._blocked(self._line(self.home), from_line=True):
                return None
            new = self._way_to(self.home, speed, scale)
            if self._blocked(new):
                return None
            self._change(self.home, new, RECOVERY if self.home == GLOBAL_LINE else TRANSITION)
            self.maneuver = ''
            return f'{self.state}: back to line {self.home}'
        state = self.held[1] if self.held else self.state
        targets = [i for i in range(self.lanes.count + 1) if i != self.target or state in (TRANSITION, RECOVERY)]
        plan = planner.plan(self.obstacles, self.driven, targets, self.s, self.d, speed, scale)
        swerving = self.maneuver == SWERVE and self.moving and way < planner.config.committed
        if swerving and plan.stage in (SWERVE, SLOW, STOP):
            return None             # braking or a new turn in the middle of it takes the grip that turns the car
        if plan.stage not in (SLOW, STOP):
            self._change(plan.target, plan.reference, TRANSITION)
            self.maneuver = plan.stage
            self.margin = min(self.margin, plan.gap - 0.03)     # a narrow way out is not replaced for being narrow
            return f'{plan.stage}: line {plan.target} over {plan.reference.length:.1f} m, blocked in {way:.1f} m'
        if self.held is None:
            self.held = (self.reference, self.state)
        changed = self.maneuver != plan.stage
        self.state = self.maneuver = plan.stage
        if changed or abs(plan.station - self.braked) > 1:
            self._set_reference(plan.reference)
            self.braked = plan.station
        return f'{plan.stage}: no line is free, blocked in {way:.1f} m' if changed else None

    def update(self, s, d):
        """Called at every position; returns True when the state changed."""
        if self.s is not None:
            length = self.lanes.base.length
            self.travelled += (s - self.s + length / 2.0) % length - length / 2.0
        self.s, self.d = s, d
        self.current_lane = self.lanes.nearest(s, d, self.current_lane)
        if not self.moving or self.travelled < self.reference.length:
            return False
        if self.reference.length > 0.0:
            self._set_reference(self._line(self.target))
        if abs(self.error) > self.arrive_error:
            return False
        self.state = GB_TRACK if self.target == GLOBAL_LINE else lane_state(self.target)
        return True
