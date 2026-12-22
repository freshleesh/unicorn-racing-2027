"""GB_TRACK, TRANSITION, LANE_1..N, RECOVERY and SLOW. No ROS: requests, obstacles and the car's offset in,
reference out.

A request is a line number: 0 the global raceline, 1..N a lane. The requested line is `home`: avoid()
leaves it for an obstacle and goes back to it.
"""
import math

from unicorn_lane_changer.avoidance import FREE, SLOW, SWERVE, AvoidanceConfig, Planner
from unicorn_speed_fit.apply import blend
from unicorn_lane_changer.transition import Reference, TransitionConfig, plan_change, plan_recovery

GB_TRACK, TRANSITION, RECOVERY = 'GB_TRACK', 'TRANSITION', 'RECOVERY'
GLOBAL_LINE = 0
GONE = 3        # plans in a row without the obstacle before the car goes back; one scan may miss it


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
        self.s = self.d = self.yaw = None
        self.free_since = 0         # plans in a row that found the home line free during an avoidance
        self.travelled = 0.0
        self.home = GLOBAL_LINE
        self.planner = Planner(lanes, avoidance or AvoidanceConfig(), self.config)
        self.maneuver = ''          # stage of the last avoidance, '' when there is none
        self.held = None            # (reference, state) that go on when SLOW ends
        self.braked = -1            # station from which SLOW has its speed
        self.margin = self.planner.config.keep_margin       # [m] below it the present plan is replaced
        self.obstacles = []
        self.offered = None         # (speeds of all lines, limits) that wait for the end of a manoeuvre
        self.blended = None         # reference on which the car goes over to new speeds
        self.since_blend = 0.0

    def _line(self, number):
        return Reference(self.lanes.d[number], self.lanes.v[number])

    def _set_reference(self, reference):
        self.reference = reference
        self.revision += 1

    def offer_speeds(self, speeds, limits):
        """New speeds of the raceline and the lanes, and the a_y, a_acc and a_dec they were made with."""
        self.offered = (speeds, limits)

    def _take_speeds(self):
        if self.offered is None or self.moving or self.held:
            return
        speeds, limits = self.offered
        self.offered = None
        self.lanes.v = speeds
        self.lanes.limits = {**self.lanes.limits, **limits}
        line = self._line(self.target)
        self.blended = Reference(line.d, blend(self.reference.v, line.v, self.lanes.base.ahead(self.s)))
        self.since_blend = 0.0
        self._set_reference(self.blended)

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
        """The reference without the braking that may be on it."""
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
            # a swerve is over before a new line would help, and it has no grip left for one
            busy = self.moving and (self.maneuver in ('', SWERVE) or self.state == RECOVERY)
            if busy or self.target == self.home or self._blocked(self._line(self.home), from_line=True):
                self.free_since = 0
                return None
            new = self._way_to(self.home, speed, scale)
            if self._blocked(new):
                self.free_since = 0
                return None
            self.free_since += 1
            if self.moving and self.free_since < GONE:
                return None
            self._change(self.home, new, RECOVERY if self.home == GLOBAL_LINE else TRANSITION)
            self.maneuver = ''
            return f'{self.state}: back to line {self.home}'
        state = self.held[1] if self.held else self.state
        targets = [i for i in range(self.lanes.count + 1) if i != self.target or state in (TRANSITION, RECOVERY)]
        self.free_since = 0
        plan = planner.plan(self.obstacles, self.driven, targets, self.s, self.d, speed, scale, self.yaw)
        if self.moving and plan.stage in (SWERVE, FREE, SLOW):
            # braking or a new turn in the middle of a swerve takes the grip that turns the car
            if self.maneuver == SWERVE and way < planner.config.committed:
                return None
            if self.maneuver == FREE and (plan.stage == SLOW or plan.gap < 0.03 + planner.room(
                    self.obstacles, self.reference, self.s, self.d, way + 1.5)):
                return None
        if plan.stage != SLOW:
            again = plan.stage == self.maneuver == FREE
            self._change(plan.target, plan.reference, TRANSITION)
            self.maneuver = plan.stage
            self.margin = min(self.margin, plan.gap - 0.03)     # a narrow way out is not replaced for being narrow
            if again:
                return None
            where = f'beside the lanes, room {plan.gap:.2f} m, to' if plan.stage == FREE else ''
            return (f'{plan.stage}: {where} line {plan.target} over {plan.reference.length:.1f} m, '
                    f'blocked in {way:.1f} m').replace(':  ', ': ')
        if self.held is None:
            self.held = (self.reference, self.state)
        changed = self.maneuver != SLOW
        self.state = self.maneuver = SLOW
        if changed or abs(plan.station - self.braked) > 1:
            self._set_reference(plan.reference)
            self.braked = plan.station
        return f'{SLOW}: no way around yet, blocked in {way:.1f} m' if changed else None

    def update(self, s, d, yaw=None):
        """Called at every position; returns True when the state changed. `yaw` [rad] is the car's in the map."""
        self.yaw = yaw
        if self.s is not None:
            length = self.lanes.base.length
            step = (s - self.s + length / 2.0) % length - length / 2.0
            self.travelled += step
            self.since_blend += step
        self.s, self.d = s, d
        if self.reference is self.blended and self.since_blend > self.lanes.base.length / 2.0:
            self._set_reference(self._line(self.target))    # before the car comes to the blended part again
        self._take_speeds()
        self.current_lane = self.lanes.nearest(s, d, self.current_lane)
        if not self.moving or self.travelled < self.reference.length:
            return False
        if self.reference.length > 0.0:
            self._set_reference(self._line(self.target))
        if abs(self.error) > self.arrive_error:
            return False
        self.state = GB_TRACK if self.target == GLOBAL_LINE else lane_state(self.target)
        return True
