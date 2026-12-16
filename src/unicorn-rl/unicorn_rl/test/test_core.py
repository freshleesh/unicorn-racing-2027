"""unicorn_rl.core without ROS: plain `python -m pytest src/unicorn-rl/unicorn_rl/test`.

The control-loop tests need the rl-racing checkout ($RL_RACING, or ../rl-racing next to this repository)
and torch; they are skipped otherwise.
"""
import math
import os
import pathlib
import sys

import pytest

HERE = pathlib.Path(__file__).resolve()
sys.path.insert(0, str(HERE.parents[1]))
REPO = HERE.parents[4]
MAP = 'map_1127_1959'

from unicorn_rl import core  # noqa: E402


def test_mount_rotation_backwards_imu():
    R = core.quat_to_matrix(0.0, 0.0, 1.0, 0.0)  # yaw 180 deg (the MicroStrain is mounted backwards)
    ax, ay, az = core.rotate(R, (1.0, 2.0, 9.81))
    assert (ax, ay, az) == pytest.approx((-1.0, -2.0, 9.81))


def test_mount_rotation_upside_down_keeps_gravity_up():
    R = core.quat_to_matrix(1.0, 0.0, 0.0, 0.0)  # roll 180 deg
    assert core.rotate(R, (0.0, 0.0, -9.81)) == pytest.approx((0.0, 0.0, 9.81))
    assert core.rotate(R, (0.0, 0.0, 0.5))[2] == pytest.approx(-0.5)  # gyro z flips too


def test_yaw_from_quat():
    a = 2.3
    assert core.yaw_from_quat(0.0, 0.0, math.sin(a / 2), math.cos(a / 2)) == pytest.approx(a)


def test_gate_edge_fires_once_per_engage():
    g = core.GateEdge('Autonomous')
    assert [g.update(s) for s in ('Manual', 'Autonomous None', 'Autonomous None', 'Estop', 'Autonomous None')] \
        == [False, True, False, False, True]


def test_raceline_dir(tmp_path, monkeypatch):
    (tmp_path / 'maps' / 'm' / 'raceline').mkdir(parents=True)
    (tmp_path / 'maps' / 'm' / 'raceline' / 'global_waypoints.json').write_text('{}')
    monkeypatch.setenv('UNICORN_WS', str(tmp_path))
    assert core.raceline_dir('m') == str(tmp_path / 'maps' / 'm' / 'raceline')
    with pytest.raises(RuntimeError):
        core.raceline_dir('missing')


def test_missing_rl_racing_is_a_clear_error(tmp_path):
    with pytest.raises(RuntimeError, match='rl-racing checkout not found'):
        core.add_rl_racing_to_path(str(tmp_path))


def test_policy_by_name_or_path(tmp_path, monkeypatch):
    """policy:=e0_0.33 picks src/unicorn-rl/policy/e0_0.33.pt; a path is used as given."""
    folder = tmp_path / 'src' / 'unicorn-rl' / 'policy'
    folder.mkdir(parents=True)
    for name in ('e0_0.33', 'e0_0.6'):
        (folder / f'{name}.pt').write_bytes(b'')
    (folder / 'e0_0.6.json').write_text('{}')
    monkeypatch.setenv('UNICORN_WS', str(tmp_path))
    assert core.available_policies() == ['e0_0.33', 'e0_0.6']
    assert core.resolve_policy('e0_0.6') == str(folder / 'e0_0.6.pt')
    other = tmp_path / 'elsewhere.pt'
    other.write_bytes(b'')
    assert core.resolve_policy(str(other)) == str(other)
    with pytest.raises(RuntimeError, match=r"\['e0_0.33', 'e0_0.6'\]"):
        core.resolve_policy('e0_0.45')
    with pytest.raises(RuntimeError, match='policy is empty'):
        core.resolve_policy('')


# ── control loop with the real rl_racing.common.deploy ──────────────────────────────────────

def _rl_racing_root():
    for c in (os.environ.get('RL_RACING', ''), str(REPO.parent / 'rl-racing')):
        if c and os.path.isfile(os.path.join(c, core.DEPLOY_MODULE)):
            return c
    return None


@pytest.fixture(scope='module')
def deploy():
    root = _rl_racing_root()
    if root is None:
        pytest.skip('rl-racing checkout not found ($RL_RACING)')
    pytest.importorskip('torch')
    core.add_rl_racing_to_path(root)
    from rl_racing.common import deploy as d
    return d


def _const_policy(deploy, steer=0.0, accel=0.3):
    """Zero trunk: u = tanh(bias). A known policy to check the loop, not a trained one."""
    import torch
    from rl_racing.common.observation import ACTOR_OBS_SPEC, actor_obs_dim, symlog_mask
    dim, h = actor_obs_dim(ACTOR_OBS_SPEC), 4
    z = torch.zeros
    actor = {'trunk.0.weight': z(h, dim), 'trunk.0.bias': z(h), 'trunk.2.weight': z(h, h), 'trunk.2.bias': z(h),
             'mean_head.weight': z(2, h), 'mean_head.bias': torch.tensor([steer, accel]),
             'log_std_head.weight': z(2, h), 'log_std_head.bias': torch.full((2,), -5.0)}
    export = {'format': deploy.EXPORT_FORMAT, 'version': deploy.EXPORT_VERSION, 'actor': actor,
              'feature_norm': False, 'log_std_min': -5.0, 'log_std_max': 2.0,
              'scaler': {'running_mean': z(dim, dtype=torch.float64), 'running_variance': torch.ones(dim, dtype=torch.float64),
                         'epsilon': 1e-8, 'clip_threshold': 5.0, 'symlog_mask': symlog_mask(ACTOR_OBS_SPEC)},
              'weights': 'policy_ema', 'action': 'expected', 'steer_residual_enabled': True,
              'constants': deploy.deploy_constants(), 'source': {}}
    return deploy.PolicyRuntime(export)


@pytest.fixture(scope='module')
def ref(deploy):
    from rl_racing.common.track_data import RefPath
    return RefPath.from_waypoints_json(str(REPO / 'maps' / MAP / 'raceline'))


def _loop(deploy, ref, **kw):
    return core.ControlLoop(deploy.RlDriver(_const_policy(deploy), ref), deploy, **kw)


def _on_raceline(ref, s=1.0, d=0.0):
    from rl_racing.common.frenet import FrenetTrack
    import torch
    ft = FrenetTrack(ref, device='cpu')
    p, psi = ft.point_at(torch.tensor([s]), torch.tensor([d]))
    return float(p[0, 0]), float(p[0, 1]), float(psi[0])


def test_loop_reports_missing_and_stale_inputs(deploy, ref):
    loop = _loop(deploy, ref, speed_max=1.0)
    assert loop.tick(0.0).reason == 'no_state'
    x, y, yaw = _on_raceline(ref)
    loop.set_state(core.State(x, y, yaw, 1.0, 0.0, 0.0), 0.0)
    loop.set_imu(core.Imu(0.0, 0.0, 0.0), 0.0)
    assert loop.tick(0.0).reason == 'no_wheel'
    loop.set_wheel(1.0, 0.0)
    c = loop.tick(0.05)
    assert c.valid and 0.0 <= c.speed <= 1.0 + 1e-9
    assert loop.tick(0.5).reason == 'stale_state'
    assert loop.tick(0.5).speed == 0.0


def test_loop_stops_off_track(deploy, ref):
    loop = _loop(deploy, ref, max_lateral_error=0.5)
    x, y, yaw = _on_raceline(ref, d=0.8)
    loop.set_state(core.State(x, y, yaw, 1.0, 0.0, 0.0), 0.0)
    loop.set_imu(core.Imu(0.0, 0.0, 0.0), 0.0)
    loop.set_wheel(1.0, 0.0)
    c = loop.tick(0.0)
    assert not c.valid and c.reason == 'off_track' and c.speed == 0.0


def test_loop_drives_a_lap_of_this_repos_map(deploy, ref):
    """Kinematic car + first-order VESC speed loop and servo: PP base with u = (0, tanh 0.3) at speed_max 2."""
    loop = _loop(deploy, ref, speed_max=2.0)
    x, y, yaw = _on_raceline(ref)
    v, delta, L, dt = 0.0, 0.0, 0.33, deploy.CONTROL_PERIOD_S
    tau = loop.driver.tau
    s_prev, s_total, max_d, t = None, 0.0, 0.0, 0.0
    lap = ref.lap_length
    while s_total < lap and t < 60.0:
        r = v * math.tan(delta) / L
        loop.set_state(core.State(x, y, yaw, v, 0.0, r), t)
        loop.set_imu(core.Imu(0.0, v * r, r), t)
        loop.set_wheel(v, t)
        c = loop.tick(t)
        assert c.valid, c.reason
        s = loop.last['s']
        if s_prev is not None:
            s_total += (s - s_prev + 0.5 * lap) % lap - 0.5 * lap
        s_prev, max_d = s, max(max_d, abs(loop.last['d']))
        delta += (c.steer - delta) * dt / 0.06
        v += (c.speed - v) * dt / tau
        x, y, yaw = x + v * math.cos(yaw) * dt, y + v * math.sin(yaw) * dt, yaw + v * math.tan(delta) / L * dt
        t += dt
    assert s_total >= lap, f'{s_total:.1f} of {lap:.1f} m in {t:.0f} s'
    assert max_d < 0.15


def test_loop_refills_history_after_a_stop(deploy, ref):
    """A stop (stale input) and then valid input again is an episode start: the driver resets once."""
    loop = _loop(deploy, ref, speed_max=1.0)
    resets = []
    real_reset = loop.driver.reset
    loop.driver.reset = lambda: (resets.append(1), real_reset())
    x, y, yaw = _on_raceline(ref)

    def feed(t):
        loop.set_state(core.State(x, y, yaw, 1.0, 0.0, 0.0), t)
        loop.set_imu(core.Imu(0.0, 0.0, 0.0), t)
        loop.set_wheel(1.0, t)

    feed(0.0)
    assert loop.tick(0.0).valid and loop.tick(0.02).valid
    assert len(resets) == 1
    assert loop.tick(1.0).reason == 'stale_state'
    feed(1.0)
    assert loop.tick(1.0).valid
    assert len(resets) == 2


def test_loop_records_what_it_measured_asked_and_sent(deploy, ref, tmp_path):
    """record:=<dir>: one row per tick with a measurement; a stop is a row with valid False and 0 sent."""
    from rl_racing.common import runlog
    w = runlog.RunLogWriter(str(tmp_path), 'run', {'source': 'test'}, chunk_rows=2)
    loop = _loop(deploy, ref, speed_max=1.0, max_lateral_error=0.5, recorder=w)
    x, y, yaw = _on_raceline(ref)
    assert loop.tick(0.0).reason == 'no_state'  # nothing measured: no row
    for i in range(3):
        loop.set_state(core.State(x, y, yaw, 1.0, 0.0, 0.0, stamp=10.0 + 0.02 * i), 0.02 * i)
        loop.set_imu(core.Imu(0.0, 0.0, 0.0), 0.02 * i)
        loop.set_wheel(1.0, 0.02 * i)
        assert loop.tick(0.02 * i).valid
    xo, yo, yawo = _on_raceline(ref, d=0.8)
    loop.set_state(core.State(xo, yo, yawo, 1.0, 0.0, 0.0, stamp=10.06), 0.06)
    assert loop.tick(0.06).reason == 'off_track'
    loop.close()
    (a, meta), = runlog.load_runlogs(str(tmp_path))
    assert meta['source'] == 'test'
    assert a['valid'].tolist() == [True, True, True, False]
    assert a['reason'].tolist() == ['', '', '', 'off_track']
    assert a['stamp'].tolist() == pytest.approx([10.0, 10.02, 10.04, 10.06])
    assert (a['speed'][3], a['steer'][3]) == (0.0, 0.0)
    assert math.isfinite(a['accel'][3])  # what the policy asked for is kept, the car got 0
    assert all(0.0 < v <= 1.0 + 1e-9 for v in a['speed'][:3])


# ── trim: run-log metadata, saving the estimates, diagnostics ───────────────────────────────

def test_diagnostics_are_flat_strict_json():
    import json
    d = core.diagnostics({'reason': '', 'speed': 1.234567, 'u': [0.123456, math.nan], 'n': 3,
                          'trim': {'mode': 'online', 'steer_gain': 0.987654, 'est_tau_accel': math.inf}})
    assert d == {'reason': '', 'speed': 1.2346, 'u': [0.1235, None], 'n': 3,
                 'trim_mode': 'online', 'trim_steer_gain': 0.9877, 'trim_est_tau_accel': None}
    json.loads(json.dumps(d, allow_nan=False))


def _drive_loop(loop, ref, seconds, steer_gain=1.0, steer_offset=0.0, tau_a=0.21, tau_d=0.0525):
    """Kinematic car; steering link delta = gain * sent + offset through a 0.06 s servo, an asymmetric speed loop."""
    x, y, yaw = _on_raceline(ref)
    v = delta = t = 0.0
    L, dt = 0.33, 0.02
    while t < seconds:
        r = v * math.tan(delta) / L
        loop.set_state(core.State(x, y, yaw, v, 0.0, r), t)
        loop.set_imu(core.Imu(0.0, v * r, r), t)
        loop.set_wheel(v, t)
        c = loop.tick(t)
        assert c.valid, c.reason
        delta += (steer_gain * c.steer + steer_offset - delta) * dt / 0.06
        v += (c.speed - v) * dt / (tau_a if c.speed >= v else tau_d)
        x, y, yaw = x + v * math.cos(yaw) * dt, y + v * math.sin(yaw) * dt, yaw + v * math.tan(delta) / L * dt
        t += dt
    return t


def test_trim_online_records_its_state_and_saves_a_trim_file(deploy, ref, tmp_path):
    """trim:=online with record and trim_save: the meta says which trim ran, each row has the estimates,
    the saved file loads as the next run's trim_file and the diagnostics stay strict JSON."""
    import json

    from rl_racing.common import runlog
    from rl_racing.common.trim import TrimSet
    trim = deploy.make_trim('online', parts='steer,speed', warmup=100, ramp=100)
    w = runlog.RunLogWriter(str(tmp_path / 'log'), 'run', {'source': 'test', 'trim': core.trim_meta(trim)})
    loop = core.ControlLoop(deploy.RlDriver(_const_policy(deploy), ref, trim=trim), deploy, speed_max=2.0, recorder=w)
    saver = core.TrimSaver(trim, str(tmp_path / 'trims' / 'online.json'), period=5.0)
    assert not saver.save()  # no samples yet: an existing good file is not replaced
    _drive_loop(loop, ref, 18.0, steer_offset=math.radians(1.5))
    assert saver.maybe_save(0.0) is False and saver.maybe_save(5.0) is True
    loop.close()
    back = TrimSet.load(saver.path)
    assert abs(back.steer.offset - math.radians(1.5)) < math.radians(0.5)
    assert back.source['n_steer'] > 0 and back.source['n_speed'] > 0
    (a, meta), = runlog.load_runlogs(str(tmp_path / 'log'))
    assert meta['trim']['mode'] == 'online' and meta['trim']['parts'] == ['steer', 'speed']
    assert a['w_steer'][-1] == 1.0 and a['n_steer'][-1] > 200
    assert abs(a['steer'][-1] - a['steer_nominal'][-1]) > 0.01  # the offset is being taken out
    diag = core.diagnostics({**loop.last, 'trim': {'mode': trim.mode, **trim.last}})
    json.loads(json.dumps(diag, allow_nan=False))
    assert diag['trim_mode'] == 'online' and diag['trim_w_steer'] == 1.0


# ── local planner path as d_ref (dref_topic, ur-racestack A* /behavior_strategy) ──────────────────

class _FakeDriver:
    """set_dref_xy / clear_dref only: what PlanFollower calls. The planner's s is taken as ours."""

    def __init__(self):
        self.target = None

    def set_dref_xy(self, x, y, s):
        if any(not math.isfinite(v) for v in (*x, *y, *s)):
            raise ValueError('NaN in the path')
        self.target = (list(x), list(y))
        return list(s), [0.0] * len(s)

    def clear_dref(self):
        self.target = None


def _plan(s0=3.0, n=11, step=0.1, vx=1.0, state='ASTAR', lap=25.0):
    s = [(s0 + k * step) % lap for k in range(n)]
    v = vx if isinstance(vx, list) else [vx] * n
    return core.LocalPlan(x=[float(k) for k in range(n)], y=[0.0] * n, s=s, vx=v, state=state)


def test_plan_follower_uses_the_newest_plan_and_times_out():
    drv = _FakeDriver()
    f = core.PlanFollower(drv, lap=25.0, timeout=0.3)
    f.update(0.0)
    assert f.status == 'waiting' and drv.target is None
    f.set_plan(_plan(), 0.0)
    f.set_plan(_plan(s0=4.0), 0.02)  # two before a tick: the newer one is used
    f.update(0.02)
    assert f.status == 'following' and f.points == 11 and drv.target is not None
    assert f.age(0.12) == pytest.approx(0.1)
    f.update(0.3)
    assert f.status == 'following'
    f.update(0.33)  # 0.31 s after the last plan
    assert f.status == 'timeout' and drv.target is None and math.isnan(f.age(0.33))
    f.set_plan(_plan(), 1.0)
    f.update(1.0)
    f.set_plan(core.LocalPlan([], [], [], [], 'ASTAR'), 1.02)
    f.update(1.02)
    assert f.status == 'empty' and drv.target is None


def test_plan_follower_rejects_a_bad_plan_and_drops_the_old_target():
    drv = _FakeDriver()
    f = core.PlanFollower(drv, lap=25.0)
    f.set_plan(_plan(), 0.0)
    f.update(0.0)
    bad = _plan()
    bad.x[3] = math.nan
    f.set_plan(bad, 0.02)
    f.update(0.02)
    assert f.status == 'rejected' and f.rejected == 1 and 'NaN' in f.error and drv.target is None
    short = _plan()
    short.vx = short.vx[:3]
    f.set_plan(short, 0.04)
    f.update(0.04)
    assert f.status == 'rejected' and f.rejected == 2
    with pytest.raises(ValueError):
        core.PlanFollower(drv, lap=25.0, timeout=0.0)


def test_plan_follower_caps_speed_only_while_blocked():
    """ASTAR_BLOCKED: the cap is the planned speed at the car (here braking 1.0 -> 0 over 1 m, across the
    lap end); ASTAR: no cap (the policy keeps its own speed)."""
    drv = _FakeDriver()
    f = core.PlanFollower(drv, lap=25.0)
    vx = [1.0 - 0.1 * k for k in range(11)]
    f.set_plan(_plan(s0=24.5, vx=vx, state='ASTAR'), 0.0)
    f.update(0.0)
    assert f.speed_cap(24.7) == math.inf and not f.blocked
    f.set_plan(_plan(s0=24.5, vx=vx, state='ASTAR_BLOCKED'), 0.02)
    f.update(0.02)
    assert f.blocked
    assert f.speed_cap(24.75) == pytest.approx(0.75)
    assert f.speed_cap(0.05) == pytest.approx(0.45)   # past the lap end: s wrapped to 0
    assert f.speed_cap(24.0) == pytest.approx(1.0)    # behind the first point: its speed
    assert f.speed_cap(2.0) == pytest.approx(0.0)     # past the last point: its speed
    assert f.speed_cap(None) == pytest.approx(0.0)    # car not located yet: the lowest
    f.update(1.0)
    assert f.status == 'timeout' and f.speed_cap(24.75) == math.inf


def _astar_like(ft, s_car, d_car, obstacle_s=12.0, side=0.3, horizon=8.0, ds=0.1, v=1.0, blocked=False):
    """A plan as A* gives it: from the car (its d) on, 0.1 m apart, a smooth step to `side` around obstacle_s,
    map-frame points; blocked: speed braking to 0 at obstacle_s - 0.5."""
    import torch

    def q(x):
        x = min(max(x, 0.0), 1.0)
        return 10 * x ** 3 - 15 * x ** 4 + 6 * x ** 5
    n = round(horizon / ds) + 1
    s = [(s_car + k * ds) % ft.lap for k in range(n)]

    def target(a):  # a: unwrapped s
        return side * (q((a - (obstacle_s - 3.0)) / 2.0) - q((a - (obstacle_s + 1.0)) / 2.0))
    d, vx = [], []
    for k in range(n):
        a = s_car + k * ds
        d.append(target(a) + (d_car - target(s_car)) * (1.0 - q(k * ds / 1.5)))  # from the car's d onto the path
        stop = obstacle_s - 0.5 - a
        vx.append(min(v, math.sqrt(max(0.0, 2.0 * 3.0 * stop))) if blocked else v)
    p, _ = ft.point_at(torch.tensor(s, dtype=torch.float64), torch.tensor(d, dtype=torch.float64))
    return core.LocalPlan(x=p[:, 0].tolist(), y=p[:, 1].tolist(), s=s, vx=vx,
                          state='ASTAR_BLOCKED' if blocked else 'ASTAR')


def _drive_with_planner(loop, ref, seconds, plan_fn, t0=0.0, s0=6.0, state=None):
    """Kinematic car; every 0.05 s (the scan rate) a new plan from plan_fn(s_car, d_car) unless it returns None."""
    import torch
    from rl_racing.common.frenet import FrenetTrack
    ft = FrenetTrack(ref, device='cpu', dtype=torch.float64)
    if state is None:
        x, y, yaw = _on_raceline(ref, s=s0)
        v = delta = 0.0
    else:
        x, y, yaw, v, delta = state
    L, dt, t = 0.33, 0.02, t0
    rows = []
    while t < t0 + seconds - 1e-9:
        if round(t / dt) % 3 == 0 and loop.last.get('s') is not None:
            plan = plan_fn(ft, loop.last['s'], loop.last['d'])
            if plan is not None:
                loop.plan.set_plan(plan, t)
        r = v * math.tan(delta) / L
        loop.set_state(core.State(x, y, yaw, v, 0.0, r), t)
        loop.set_imu(core.Imu(0.0, v * r, r), t)
        loop.set_wheel(v, t)
        c = loop.tick(t)
        assert c.valid, c.reason
        rows.append({**loop.last, 't': t, 'cmd_speed': c.speed})
        delta += (c.steer - delta) * dt / 0.06
        v += (c.speed - v) * dt / loop.driver.tau
        x, y, yaw = x + v * math.cos(yaw) * dt, y + v * math.sin(yaw) * dt, yaw + v * math.tan(delta) / L * dt
        t += dt
    return rows, (x, y, yaw, v, delta)


def test_loop_follows_an_astar_path_brakes_when_blocked_and_falls_back(deploy, ref):
    """dref_topic: the car goes 0.3 m to the side around s 12 and back, the target is what the plan says, a
    blocked plan stops the car in front of the block, and without plans the target is the raceline again."""
    import json
    drv = deploy.RlDriver(_const_policy(deploy), ref)
    plan = core.PlanFollower(drv, ref.lap_length, timeout=0.3)
    loop = core.ControlLoop(drv, deploy, speed_max=1.5, max_lateral_error=0.2, plan=plan)
    rows, st = _drive_with_planner(loop, ref, 8.0, lambda ft, s, d: _astar_like(ft, s, d))
    near = [r for r in rows if 11.0 < r['s'] < 12.5]
    assert near and min(r['d'] for r in near) > 0.2, 'did not go around'
    assert max(abs(r['d'] - r['d_ref']) for r in rows) < 0.1
    assert all(r['dref_active'] for r in rows[5:]) and rows[-1]['speed_cap'] == 1.5
    # each plan starts at the car's d, so a small overshoot after the bend stays in the target for a while
    after = [r for r in rows if 17.0 < r['s'] < 18.0]
    assert after and max(abs(r['d']) for r in after) < 0.05, 'did not come back to the raceline'

    # blocked: obstacle 3 m ahead of where the car is now; the speed cap brakes it to a stop before it
    s_block = rows[-1]['s'] + 3.0
    rows_b, st = _drive_with_planner(loop, ref, 4.0, lambda ft, s, d: _astar_like(
        ft, s, d, obstacle_s=s_block if s_block > s else s_block + ft.lap, side=0.0, blocked=True),
        t0=8.0, state=st)
    assert rows_b[-1]['speed_cap'] < 0.05 and rows_b[-1]['vx'] < 0.1
    travelled = (rows_b[-1]['s'] - rows[-1]['s']) % ref.lap_length
    assert 1.5 < travelled < 3.0, f'stopped after {travelled:.2f} m, the block is 3 m ahead'

    # the planner stops: after the timeout the target is the raceline and the cap is speed_max
    rows_c, _ = _drive_with_planner(loop, ref, 1.0, lambda ft, s, d: None, t0=12.0, state=st)
    assert plan.status == 'timeout' and rows_c[-1]['speed_cap'] == 1.5
    assert rows_c[-1]['d_ref'] == 0.0 and not rows_c[-1]['dref_active']
    diag = core.diagnostics({**loop.last, 'dref': plan.diagnostics(13.0)})
    json.loads(json.dumps(diag, allow_nan=False))
    assert diag['dref_status'] == 'timeout' and diag['dref_received'] > 100


def test_loop_off_track_is_measured_from_the_planned_path(deploy, ref):
    """With a plan 0.6 m to the side, a car on that path is not off track (max_lateral_error 0.3); on the
    raceline it is."""
    drv = deploy.RlDriver(_const_policy(deploy), ref)
    plan = core.PlanFollower(drv, ref.lap_length)
    loop = core.ControlLoop(drv, deploy, speed_max=1.0, max_lateral_error=0.3, plan=plan)
    import torch
    from rl_racing.common.frenet import FrenetTrack
    ft = FrenetTrack(ref, device='cpu', dtype=torch.float64)
    s = [16.0 + 0.1 * k for k in range(40)]
    p, _ = ft.point_at(torch.tensor(s, dtype=torch.float64), torch.full((40,), 0.6, dtype=torch.float64))
    plan.set_plan(core.LocalPlan(p[:, 0].tolist(), p[:, 1].tolist(), s, [1.0] * 40, 'ASTAR'), 0.0)
    for d, ok in ((0.6, True), (0.0, False)):
        x, y, yaw = _on_raceline(ref, s=16.5, d=d)
        loop.set_state(core.State(x, y, yaw, 1.0, 0.0, 0.0), 0.0)
        loop.set_imu(core.Imu(0.0, 0.0, 0.0), 0.0)
        loop.set_wheel(1.0, 0.0)
        c = loop.tick(0.0)
        assert c.valid == ok and (ok or c.reason == 'off_track')
