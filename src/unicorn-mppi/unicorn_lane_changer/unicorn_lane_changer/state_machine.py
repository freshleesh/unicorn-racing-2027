"""GB_TRACK, TRANSITION, LANE_1..N and RECOVERY. No ROS: requests and the car's offset in, reference out.

A request is a line number: 0 the global raceline, 1..N a lane. Who decides on it (keyboard now, a
detection based planner later) is not known here.
"""
from unicorn_lane_changer.transition import Reference, TransitionConfig, plan_change, plan_recovery

GB_TRACK, TRANSITION, RECOVERY = 'GB_TRACK', 'TRANSITION', 'RECOVERY'
GLOBAL_LINE = 0


def lane_state(lane):
    return f'LANE_{lane}'


class LaneStateMachine:
    def __init__(self, lanes, config=None, arrive_error=0.15):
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
            return False, f'already {self.state}'
        if line == GLOBAL_LINE:
            new = plan_recovery(self.lanes, self.reference, line, self.s, self.d, speed, self.config, scale)
        else:
            new = plan_change(self.lanes, self.reference, line, self.s, self.d, speed, self.config, scale)
        self._set_reference(new)
        self.target = line
        self.travelled = 0.0
        self.state = RECOVERY if line == GLOBAL_LINE else TRANSITION
        return True, (f'{self.state} over {new.length - new.braking:.1f} m'
                      + (f' after {new.braking:.1f} m on the old line' if new.braking else ''))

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
