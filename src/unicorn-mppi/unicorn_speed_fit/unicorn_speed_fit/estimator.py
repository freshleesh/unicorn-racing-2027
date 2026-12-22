"""Online estimate of the car's acceleration limits a_y, a_acc and a_dec from what it does at the limit. No ROS.

A manoeuvre (one bend, one braking, one acceleration) gives at most one value: the acceleration held while
the tyres were saturated, or a little more than the estimate when that was reached without saturation. Driving
well below the limit changes nothing, so a low speed_scale does not lower the estimates.
"""
import math
from dataclasses import dataclass

import numpy as np

A_Y, A_ACC, A_DEC = 'a_y', 'a_acc', 'a_dec'


@dataclass
class EstimatorConfig:
    wheelbase: float = 0.33         # [m]
    understeer: float = 0.0065      # [rad per m/s^2] of the linear tyres (laptop/ctrl_id)
    steer_delay: float = 0.05       # [s] command to yaw rate
    imu_x: float = 0.27             # [m] of the IMU ahead of base_link
    filter_time: float = 0.04       # [s]
    min_speed: float = 1.5          # [m/s]
    min_accel: float = 1.0          # [m/s^2] a manoeuvre starts and ends here
    lock_slip: float = 0.15         # wheels slower than the car by this share: braking is saturated
    spin_slip: float = 0.20         # wheels faster; 0.05-0.10 is normal while accelerating
    speed_delay: float = 0.06       # [s] and
    speed_time: float = 0.20        # [s] of the speed loop (laptop/ctrl_id/sim.py): demand = (command - speed) / time
    excess: float = 1.25            # demanded / achieved acceleration from which the tyres are saturated
    min_bend: float = 0.5           # [s] shorter ones are steering corrections
    min_push: float = 0.3           # [s] the same for braking and accelerating
    # A manoeuvre's value is the highest acceleration held this long in total [s]: the rest of it is building the
    # acceleration up or letting go. Braking and accelerating are over sooner than bends.
    peak_hold: float = 0.2
    push_hold: float = 0.1
    hold: float = 0.08              # [s] shortest wheel slip that counts
    max_other: float = 0.7         # share of the other axis' limit above which a manoeuvre says too little
    reached: float = 0.95           # share of the estimate held without saturation that shows there is more,
    more: float = 1.10              #     taken as this share of the estimate
    gain: float = 0.3               # share of the difference taken per manoeuvre, up and down alike
    lower: float = 1.5              # [m/s^2] the estimates stay between these
    upper: float = 9.0


@dataclass
class Event:
    axis: str
    value: float
    saturated: bool
    before: float
    after: float


class _Manoeuvre:
    def __init__(self):
        self.samples = []
        self.time = self.slip_time = self.demanded_time = 0.0


class LimitEstimator:
    def __init__(self, limits, config=None):
        self.config = config or EstimatorConfig()
        self.limits = {}
        self.reset(limits)

    def reset(self, limits):
        c = self.config
        self.limits = {k: min(max(float(limits[k]), c.lower), c.upper) for k in (A_Y, A_ACC, A_DEC)}
        self.counts = {k: 0 for k in self.limits}
        self.recent = {k: [] for k in self.limits}
        self.commands = []
        self.ax = self.ay = self.demand = self.pull = None
        self.time = None
        self.running = {}

    def command(self, t, steering, speed):
        self.commands.append((t, steering, speed))
        while len(self.commands) > 2 and self.commands[1][0] < t - 1.0:
            self.commands.pop(0)

    def interrupt(self):
        """Forget the unfinished manoeuvres: the car is not driven by the computer, or data are missing."""
        self.running, self.time = {}, None

    def _commanded(self, t, column):
        found = self.commands[0][column]
        for entry in self.commands:
            if entry[0] > t:
                break
            found = entry[column]
        return found

    def update(self, t, speed, wheel_speed, yaw_rate, imu_ax, imu_ay):
        """One IMU sample, accelerations and yaw rate in base_link axes; returns the finished events."""
        c = self.config
        if not math.isfinite(speed + wheel_speed + yaw_rate + imu_ax + imu_ay):
            self.interrupt()
            return []
        if self.time is None or not self.commands or not 0.0 < t - self.time < 0.1:
            self.interrupt()
            self.time = t
            self.ax = self.ay = self.demand = self.pull = None
            return []
        dt, self.time = t - self.time, t

        # In a spin v * yaw_rate is far above what the tyres give, on a slope or in a contact the IMU is.
        ay = math.copysign(min(abs(speed * yaw_rate), abs(imu_ay)), yaw_rate)
        ax = imu_ax + c.imu_x * yaw_rate ** 2
        steering = self._commanded(t - c.steer_delay, 1)
        demand = speed ** 2 * math.tan(steering) / (c.wheelbase + c.understeer * speed ** 2)
        pull = (self._commanded(t - c.speed_delay, 2) - wheel_speed) / c.speed_time
        if self.ax is None:
            self.ax, self.ay, self.demand, self.pull = ax, ay, demand, pull
            return []
        share = dt / (c.filter_time + dt)
        self.ax += share * (ax - self.ax)
        self.ay += share * (ay - self.ay)
        self.demand += share * (demand - self.demand)
        self.pull += share * (pull - self.pull)
        slip = (wheel_speed - speed) / max(speed, 0.5)

        def asked(axis, demanded, achieved):
            return demanded > max(c.excess * achieved, self.limits[axis])

        moving = speed > c.min_speed
        side = math.copysign(1.0, self.ay)
        used_y = abs(self.ay) / self.limits[A_Y]
        used_x = abs(self.ax) / self.limits[A_ACC if self.ax > 0.0 else A_DEC]
        done = []
        for axis, value, slips, demanded, used in (
                (A_Y, abs(self.ay), False, asked(A_Y, side * self.demand, abs(self.ay)), used_x),
                (A_ACC, self.ax, slip > c.spin_slip, asked(A_ACC, self.pull, self.ax), used_y),
                (A_DEC, -self.ax, slip < -c.lock_slip, asked(A_DEC, -self.pull, -self.ax), used_y)):
            event = self._follow(axis, moving, value, slips, demanded, used, dt)
            if event:
                done.append(event)
        return done

    def _follow(self, axis, moving, value, slips, demanded, used, dt):
        c = self.config
        run = self.running.get(axis)
        if not moving or value < c.min_accel:
            self.running.pop(axis, None)
            return self._finish(axis, run) if run else None
        if run is None:
            run = self.running[axis] = _Manoeuvre()
        if used > c.max_other:
            return None
        whole = value / math.sqrt(1.0 - used ** 2)      # friction ellipse: what this axis would give alone
        run.time += dt
        run.samples.append((whole, dt))
        run.slip_time += dt * slips
        run.demanded_time += dt * demanded
        return None

    def _finish(self, axis, run):
        c = self.config
        if run.time < (c.min_bend if axis == A_Y else c.min_push):
            return None
        value = self._held(run, c.peak_hold if axis == A_Y else c.push_hold)
        # a demand runs ahead of the car while the acceleration builds up, slip does not
        saturated = run.slip_time >= c.hold or run.demanded_time >= c.peak_hold
        before = self.limits[axis]
        if not saturated:
            if run.slip_time or run.demanded_time or value < c.reached * before:
                return None
            value = max(value, c.more * before)
        if saturated:       # one odd manoeuvre must not move the estimate: the median with the two before it
            self.recent[axis] = (self.recent[axis] + [value])[-3:]
            typical = float(np.median((2 * [before] + self.recent[axis])[-3:]))
        else:
            self.recent[axis], typical = [], value
        after = min(max(before + c.gain * (typical - before), c.lower), c.upper)
        self.limits[axis] = after
        self.counts[axis] += 1
        return Event(axis, value, saturated, before, after)

    @staticmethod
    def _held(run, wanted):
        held = 0.0
        for value, dt in sorted(run.samples, reverse=True):
            held += dt
            if held >= wanted:
                return value
        return 0.0
