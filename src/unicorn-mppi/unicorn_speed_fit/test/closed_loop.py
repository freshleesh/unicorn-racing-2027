"""The team's ff controller on a car with known tyre limits, with the estimator and the profiles in the loop.

    python3 closed_loop.py [--scale 1.0] [--laps 12] [--off]
"""
import argparse
import math
import os

import numpy as np
import yaml

import conftest
from unicorn_control.ff_core import FFController, GainLearner, Raceline
from unicorn_speed_fit.apply import blend
from unicorn_speed_fit.estimator import EstimatorConfig, LimitEstimator
from unicorn_speed_fit.profiles import MapProfiles

MAP = 'map_1127_1959'


class Car:
    """Single track, one wheel speed for both axles (no centre differential), combined slip with a peak."""
    lf, lr, height, inertia = 0.170, 0.160, 0.04, 0.0125        # [m], [m], [m], [m^2] Iz / m
    wheel_inertia = 0.15        # share of the car's mass

    def __init__(self, x, y, yaw, along=3.2, across=3.7):
        self.x, self.y, self.yaw, self.along, self.across = x, y, yaw, along, across
        self.vx = self.vy = self.rate = self.wheel = self.steer = self.ax = self.ay = 0.0

    def _tyre(self, vx, vy, load, peak):
        sx = (self.wheel - vx) / max(abs(vx), 0.5)
        sy = -vy / max(abs(vx), 0.5)
        sx, sy = sx / 0.14, sy / peak
        slip = math.hypot(sx, sy) + 1e-9
        force = math.sin(1.4 * math.atan(2.08 * slip)) * load / slip
        return self.along * force * sx, self.across * force * sy

    def step(self, dt, speed_command, steer_command):
        self.steer += dt / 0.02 * (steer_command - self.steer)
        shift = self.height * self.ax / (self.lf + self.lr) / 9.81
        c, s = math.cos(self.steer), math.sin(self.steer)
        front = self.vy + self.lf * self.rate
        fx, fy = self._tyre(self.vx * c + front * s, front * c - self.vx * s, self.lr / (self.lf + self.lr) - shift, 0.22)
        rx, ry = self._tyre(self.vx, self.vy - self.lr * self.rate, self.lf / (self.lf + self.lr) + shift, 0.12)
        self.ax, self.ay = fx * c - fy * s + rx, fx * s + fy * c + ry
        drive = min(max((speed_command - self.wheel) / 0.20 * (1.0 + self.wheel_inertia), -9.0), 7.0)
        self.wheel = max(self.wheel + dt * (drive - fx - rx) / self.wheel_inertia, 0.0)
        self.rate += dt * (self.lf * (fx * s + fy * c) - self.lr * ry) / self.inertia
        self.vx = max(self.vx + dt * (self.ax + self.vy * self.rate), 0.0)
        self.vy += dt * (self.ay - self.vx * self.rate)
        self.x += dt * (self.vx * math.cos(self.yaw) - self.vy * math.sin(self.yaw))
        self.y += dt * (self.vx * math.sin(self.yaw) + self.vy * math.cos(self.yaw))
        self.yaw += dt * self.rate


def drive(scale=1.0, laps=10, fit=True, start=None, grip=lambda lap: (3.2, 3.7), seed=0, probe=1.03, name=MAP, **config):
    """Per lap: (time, largest error, 95 % error, estimate)."""
    rng = np.random.default_rng(seed)
    folder = os.path.join(conftest.WORKSPACE, 'maps', name, 'raceline')
    profiles = MapProfiles(folder, conftest.WORKSPACE)
    line = Raceline(os.path.join(folder, 'raceline.csv'))
    with open(os.path.join(conftest.WORKSPACE, 'src', 'unicorn_control', 'config', 'ff_controller.yaml')) as handle:
        q = yaml.safe_load(handle)['/**']['ros__parameters']
    keys = ('tau', 'zeta', 'l_min', 'steer_max_left', 'steer_max_right', 'steer_rate', 'v_max', 'v_min_cmd', 'accel',
            'decel', 'speed_preview', 'ff_preview', 'g_table_v', 'g_table_g', 'slip_per_ay', 'g_right')
    control = FFController(line, L=q['wheelbase'], g=q['g0'], speed_scale=scale, **{k: q[k] for k in keys})
    learner = GainLearner(g0=1.0, tau=q['learn_delay'], L=0.33, g_min=q['g_min'], g_max=q['g_max'])
    learner.norm = control.g_table
    estimator = LimitEstimator(start or profiles.limits, EstimatorConfig(imu_x=0.0, **config))
    if start:
        line.v = profiles.speeds(start)[0]
    car = Car(line.x[0], line.y[0], line.psi[0], *grip(0))
    learned, pending, out = set(start or ()), [(0.0, 0.0)] * 8, []
    lap, since, errors, last_s, t, step = 0, 0.0, [], 0.0, 0.0, 0
    while lap < laps and t < 60.0 * laps:
        if step % 5 == 0:       # 100 Hz
            a = rng.normal(0.0, 0.3, 2)
            events = estimator.update(t, car.vx + rng.normal(0.0, 0.05), car.wheel, car.rate + rng.normal(0.0, 0.03),
                                      car.ax + a[0], car.ay + a[1])
            if events and fit:
                learned |= {e.axis for e in events}
                limits = {k: v * (probe if k in learned else 1.0) for k, v in estimator.limits.items()}
                ahead = (line.s - last_s) % line.length
                line.v = blend(line.v, profiles.speeds(limits)[0], ahead)
        if step % 10 == 0:      # 50 Hz
            r = control.step(car.x + rng.normal(0.0, 0.01), car.y + rng.normal(0.0, 0.01), car.yaw, car.wheel, 0.02)
            learner.push_cmd(t, r['delta'])
            control.g = learner.update(t, car.wheel, car.rate, 0.02,
                                       frozen=r['saturated'] or abs(car.wheel * car.rate) > q['learn_ay_max'])
            estimator.command(t, r['delta'], r['v_cmd'])
            errors.append(abs(r['e']))
            if r['s'] < last_s - line.length / 2.0 and t - since > 2.0:
                out.append((t - since, max(errors), float(np.quantile(errors, 0.95)), dict(estimator.limits)))
                lap, since, errors = lap + 1, t, []
                car.along, car.across = grip(lap)
            last_s = r['s']
            pending = pending[1:] + [(r['v_cmd'], r['delta'])]
            if errors and errors[-1] > 2.0:
                out.append((math.nan, max(errors), math.nan, dict(estimator.limits)))
                break
        car.step(0.002, *pending[-3])
        t, step = t + 0.002, step + 1
    return out


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--scale', type=float, default=1.0)
    parser.add_argument('--laps', type=int, default=12)
    parser.add_argument('--map', default=MAP)
    parser.add_argument('--off', action='store_true')
    a = parser.parse_args()
    for i, (lap_time, worst, usual, limits) in enumerate(drive(a.scale, a.laps, not a.off, name=a.map)):
        print(f'lap {i}: {lap_time:5.2f} s, error p95 {usual * 100:4.0f} max {worst * 100:4.0f} cm, '
              + ' '.join(f'{k} {v:.2f}' for k, v in limits.items()))
