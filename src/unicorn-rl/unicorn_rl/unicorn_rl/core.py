"""ROS-free part of the RL controller: finding rl_racing, the raceline file, the IMU mount rotation,
input freshness, gate engagement and one control tick. `rl_node.py` only converts messages and calls this,
so everything here runs under plain pytest (see `test/test_core.py`).

The trim (rl-racing `rl_racing.common.trim`: online steering-link and speed-loop correction, the policy
untouched) runs inside the driver; here are only its run-log metadata (`trim_meta`), saving its estimates
(`TrimSaver`) and the flat diagnostics (`diagnostics`).

The observation, the policy and the action conventions are not here: they come from
`rl_racing.common.deploy` (repository nhg0209/rl-racing), the same code the policy was trained with.
"""
from __future__ import annotations

import math
import os
import sys
import time
from dataclasses import dataclass

DEPLOY_MODULE = os.path.join('rl_racing', 'common', 'deploy.py')


def add_rl_racing_to_path(root: str = '') -> str:
    """Put the rl-racing checkout on sys.path: `root`, else $RL_RACING, else ~/rl-racing."""
    root = os.path.abspath(os.path.expanduser(root or os.environ.get('RL_RACING', '') or '~/rl-racing'))
    if not os.path.isfile(os.path.join(root, DEPLOY_MODULE)):
        raise RuntimeError(
            f'rl-racing checkout not found at {root} (no {DEPLOY_MODULE}); set rl_racing_root or $RL_RACING')
    if root not in sys.path:
        sys.path.insert(0, root)
    return root


def raceline_dir(map_name: str, maps_root: str = '') -> str:
    """Folder holding global_waypoints.json: <maps_root>/<map>/raceline (maps_root default $UNICORN_WS/maps)."""
    if not maps_root:
        ws = os.environ.get('UNICORN_WS')
        if not ws:
            raise RuntimeError('maps_root is empty and $UNICORN_WS is not set')
        maps_root = os.path.join(ws, 'maps')
    folder = os.path.join(os.path.expanduser(maps_root), map_name, 'raceline')
    if not os.path.isfile(os.path.join(folder, 'global_waypoints.json')):
        raise RuntimeError(f'{folder}/global_waypoints.json not found')
    return folder


def policy_dir() -> str:
    """Where exported policies live: $UNICORN_WS/src/unicorn-rl/policy (not installed; read in place)."""
    ws = os.environ.get('UNICORN_WS', os.path.expanduser('~/unicorn_ws'))
    return os.path.join(ws, 'src', 'unicorn-rl', 'policy')


def available_policies(folder: str = '') -> list[str]:
    folder = folder or policy_dir()
    return sorted(f[:-3] for f in os.listdir(folder) if f.endswith('.pt')) if os.path.isdir(folder) else []


def resolve_policy(policy: str, folder: str = '') -> str:
    """`policy` is a name (`e0_0.33` -> <policy_dir>/e0_0.33.pt) or a path (contains '/' or ends in .pt)."""
    folder = folder or policy_dir()
    if not policy:
        raise RuntimeError(f'policy is empty; one of {available_policies(folder)} in {folder}, or a .pt path')
    if '/' in policy or policy.endswith('.pt'):
        path = os.path.abspath(os.path.expanduser(policy))
    else:
        path = os.path.join(folder, policy + '.pt')
    if not os.path.isfile(path):
        raise RuntimeError(f'policy {policy!r}: {path} not found; available in {folder}: '
                           f'{available_policies(folder)}')
    return path


def quat_to_matrix(x: float, y: float, z: float, w: float) -> tuple[tuple[float, float, float], ...]:
    n = math.sqrt(x * x + y * y + z * z + w * w)
    x, y, z, w = x / n, y / n, z / n, w / n
    return ((1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)),
            (2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)),
            (2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)))


def rotate(R, v: tuple[float, float, float]) -> tuple[float, float, float]:
    return tuple(R[i][0] * v[0] + R[i][1] * v[1] + R[i][2] * v[2] for i in range(3))


def yaw_from_quat(x: float, y: float, z: float, w: float) -> float:
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


@dataclass
class State:
    """Localization / estimator output: base_link (rear axle) pose in the raceline map frame, body twist.
    `stamp` is the message's header time [s] (NaN if unknown); only the run log uses it."""
    x: float
    y: float
    yaw: float
    vx: float
    vy: float
    yaw_rate: float
    stamp: float = math.nan


@dataclass
class Imu:
    """Already rotated into base_link: specific force x, y [m/s^2] and yaw rate [rad/s]."""
    ax: float
    ay: float
    yaw_rate: float


class GateEdge:
    """True once when the gate turns to passing our commands (text starting with `prefix`)."""

    def __init__(self, prefix: str):
        self.prefix = prefix
        self.engaged = False

    def update(self, text: str) -> bool:
        now = text.strip().startswith(self.prefix)
        rising = now and not self.engaged
        self.engaged = now
        return rising


@dataclass
class Command:
    speed: float
    steer: float
    accel: float
    valid: bool
    reason: str


STOP = (0.0, 0.0, 0.0)


class ControlLoop:
    """One tick: freshness checks -> CarMeasurement -> RlDriver.step -> command, or a stop with a reason.

    Inputs are set by the node as they arrive (`set_state`, `set_imu`, `set_wheel`) with the receive time
    on the node clock. Any stale or missing input, a non-finite value, or the car farther than
    `max_lateral_error` from the raceline gives speed 0 / steering 0 and refills the policy history
    on the next valid tick (an episode start, as in training).

    `recorder` (optional, `rl_racing.common.runlog.RunLogWriter`) gets one row per tick that had a full
    measurement: what was measured, what the policy asked for and what was actually sent.
    """

    def __init__(self, driver, deploy, *, max_age: float = 0.1, speed_max: float = math.inf,
                 max_lateral_error: float = 1.0, yaw_rate_source: str = 'imu', recorder=None):
        if yaw_rate_source not in ('imu', 'state'):
            raise ValueError(f'yaw_rate_source {yaw_rate_source!r} (imu | state)')
        self.driver = driver
        self.deploy = deploy
        self.max_age = max_age
        self.speed_max = speed_max
        self.max_lateral_error = max_lateral_error
        self.yaw_rate_source = yaw_rate_source
        self.state = self.imu = self.wheel = None
        self.t_state = self.t_imu = self.t_wheel = None
        self.last = {}
        self.solve_ms_max = 0.0
        self._was_valid = False
        self.recorder = recorder

    def set_state(self, s: State, t: float):
        self.state, self.t_state = s, t

    def set_imu(self, i: Imu, t: float):
        self.imu, self.t_imu = i, t

    def set_wheel(self, v: float, t: float):
        self.wheel, self.t_wheel = v, t

    def reset(self):
        self.driver.reset()

    def _input_problem(self, now: float) -> str:
        for name, value, t in (('state', self.state, self.t_state), ('imu', self.imu, self.t_imu),
                               ('wheel', self.wheel, self.t_wheel)):
            if value is None:
                return f'no_{name}'
            if now - t > self.max_age:
                return f'stale_{name}'
        return ''

    def measurement(self):
        s, i = self.state, self.imu
        r = i.yaw_rate if self.yaw_rate_source == 'imu' else s.yaw_rate
        return self.deploy.CarMeasurement(x=s.x, y=s.y, yaw=s.yaw, vx=s.vx, vy=s.vy, yaw_rate=r,
                                          ax=i.ax, ay=i.ay, v_wheel=self.wheel)

    def _stop(self, reason: str) -> Command:
        self._was_valid = False
        self.last = {'reason': reason}
        return Command(*STOP, valid=False, reason=reason)

    def _record(self, now: float, m, out, cmd: Command) -> Command:
        if self.recorder is not None:
            self.recorder.record(now, self.state.stamp, m, out, cmd.valid, cmd.reason, sent=(cmd.speed, cmd.steer))
        return cmd

    def close(self):
        """Write what the recorder still holds (call on shutdown)."""
        if self.recorder is not None:
            self.recorder.close()

    def tick(self, now: float) -> Command:
        problem = self._input_problem(now)
        if problem:
            return self._stop(problem)
        m = self.measurement()
        if not m.is_finite():
            return self._stop('nonfinite_input')
        if not self._was_valid:
            self.driver.reset()
        t0 = time.perf_counter()
        out = self.driver.step(m, v_max=self.speed_max)
        solve_ms = 1e3 * (time.perf_counter() - t0)
        self.solve_ms_max = max(self.solve_ms_max, solve_ms)
        if abs(out['d']) > self.max_lateral_error:
            return self._record(now, m, out, self._stop('off_track'))
        if not all(math.isfinite(out[k]) for k in ('speed', 'steer', 'accel')):
            return self._record(now, m, None, self._stop('nonfinite_output'))
        self._was_valid = True
        self.last = {**out, 'reason': '', 'vx': m.vx, 'v_wheel': m.v_wheel, 'solve_ms': solve_ms}
        return self._record(now, m, out, Command(out['speed'], out['steer'], out['accel'], valid=True, reason=''))


def trim_meta(trim, path: str = '') -> dict:
    """What the run log keeps about the trim: mode, parts, the file it started from and that file's values."""
    return {'mode': trim.mode, 'parts': list(trim.parts), 'file': path, 'warmup': trim.warmup, 'ramp': trim.ramp,
            'start': trim.start.to_dict()}


class TrimSaver:
    """trim_save:=<path>: the trim's estimates as a trim file (the next run's trim_file), written every `period`
    seconds and on shutdown. Nothing is written before the estimators took a sample, so a run that never
    drove does not replace a good file with its starting values."""

    def __init__(self, trim, path: str, period: float = 30.0):
        self.trim = trim
        self.path = os.path.abspath(os.path.expanduser(path))
        self.period = float(period)
        self.t_last = None
        self.saved = 0

    def samples(self) -> int:
        return int(self.trim.steer_est.rls.n + self.trim.speed_est.rls.n)

    def save(self) -> bool:
        if self.samples() == 0:
            return False
        self.trim.estimates().save(self.path)
        self.saved += 1
        return True

    def maybe_save(self, now: float) -> bool:
        if self.t_last is None:
            self.t_last = now
        if now - self.t_last < self.period:
            return False
        self.t_last = now
        return self.save()


def _round(v, nd: int = 4):
    if isinstance(v, float):
        return round(v, nd) if math.isfinite(v) else None
    if isinstance(v, (list, tuple)):
        return [_round(x, nd) for x in v]
    return v


def diagnostics(d: dict) -> dict:
    """/rl/diagnostics as flat JSON: a nested dict (`trim`) becomes `trim_<key>`, floats are rounded and a
    NaN or inf becomes null (strict JSON)."""
    flat = {}
    for k, v in d.items():
        if isinstance(v, dict):
            for kk, vv in v.items():
                flat[f'{k}_{kk}'] = _round(vv)
        else:
            flat[k] = _round(v)
    return flat
