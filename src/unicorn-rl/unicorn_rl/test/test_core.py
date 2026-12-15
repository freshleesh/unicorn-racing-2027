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
