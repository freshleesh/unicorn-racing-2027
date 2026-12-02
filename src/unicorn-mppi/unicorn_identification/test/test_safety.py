"""The runner's minimal safety rules and its run sequence, without ROS."""
import pytest

from unicorn_identification import maneuvers as mv
from unicorn_identification import safety as sf

LIMITS = sf.Limits(speed_max=3.0, steer_max=0.3, geofence_radius=5.0, estimate_timeout=0.15)


def core(**kw):
    seq = mv.build_sequence({'sequence': [
        {'name': 'go', 'type': 'hold', 'speed': 9.0, 'duration': 1.0},
        {'name': 'turn', 'type': 'ramp_steer', 'speed': 2.0, 'angle': 0.4, 'duration': 1.0,
         'lead_in': 0.0}]}, 'sim', 0.33, coast=True)
    return sf.RunnerCore(seq, LIMITS, **kw)


def estimate(t, x=0.0, y=0.0, vx=0.0, dead=False):
    return sf.Estimate(stamp=t, x=x, y=y, yaw=0.0, vx=vx, r=0.0, dead_reckoning=dead)


def run(c, t, **kw):
    kw.setdefault('estimate', estimate(t))
    return c.step(t, **kw)


def test_nothing_moves_before_the_explicit_start():
    c = core()
    for t in (0.0, 1.0, 100.0):
        out = run(c, t)
        assert out.command == mv.Command(0.0, 0.0) and not out.finished


def test_the_start_is_refused_without_a_fresh_estimate():
    c = core()
    out = c.step(1.0, estimate=None, start=True)
    assert out.command.speed == 0.0 and c.state == 'waiting' and 'estimate' in out.message
    out = c.step(2.0, estimate=estimate(1.0), start=True)          # stale
    assert c.state == 'waiting'


def test_commands_are_clipped_to_the_limits():
    c = core()
    run(c, 0.0, start=True)
    out = run(c, 0.5)
    assert out.command.speed == 3.0
    assert run(c, 1.9).command.steer == pytest.approx(0.3)


def test_segment_events_mark_start_and_end():
    c = core()
    events = []
    for i in range(0, 260):
        events += run(c, i * 0.01, start=(i == 0)).events
    assert [(e['event'], e['name']) for e in events] == [
        ('start', 'go'), ('end', 'go'), ('start', 'turn'), ('end', 'turn'), ('done', '')]
    assert c.state == 'done'


@pytest.mark.parametrize('kw, reason', [
    ({'estimate': estimate(0.0)}, 'stale'),
    ({'estimate': estimate(1.0, dead=True)}, 'dead reckoning'),
    ({'estimate': estimate(1.0, x=4.0, y=3.5)}, 'geofence'),
    ({'autonomous': False}, 'operator'),
])
def test_each_fault_stops_the_car_for_good(kw, reason):
    c = core()
    run(c, 0.0, start=True)
    out = run(c, 1.0, **kw)
    assert out.command == mv.Command(0.0, 0.0) and c.state == 'aborted'
    assert reason in out.message
    assert out.events[-1]['event'] == 'abort'
    later = run(c, 1.1)
    assert later.command == mv.Command(0.0, 0.0)
    assert run(c, 1.0 + sf.STOP_SECONDS + 0.01).finished


def test_the_geofence_is_around_the_pose_at_the_start():
    c = core()
    run(c, 0.0, start=True, estimate=estimate(0.0, x=100.0))
    run(c, 0.1, estimate=estimate(0.1, x=104.0))
    assert c.state == 'running'
    run(c, 0.2, estimate=estimate(0.2, x=105.5))
    assert c.state == 'aborted'


def test_the_start_waits_for_the_mux_to_be_autonomous_when_it_reports():
    c = core()
    run(c, 0.0, start=True, autonomous=False)
    assert c.state == 'waiting'
    run(c, 0.1, start=True, autonomous=True)
    assert c.state == 'running'


def test_a_maneuver_can_lower_the_limits_but_not_raise_them():
    seq = mv.build_sequence({'sequence': [
        {'name': 'slow', 'type': 'hold', 'speed': 2.5, 'duration': 5.0,
         'limits': {'speed_max': 1.0, 'steer_max': 9.0}},
        {'name': 'turn', 'type': 'ramp_steer', 'speed': 2.0, 'angle': 0.4, 'duration': 1.0,
         'lead_in': 0.0, 'limits': {'steer_max': 0.1}}]}, 'sim', 0.33, coast=True)
    c = sf.RunnerCore(seq, LIMITS)
    run(c, 0.0, start=True)
    assert run(c, 1.0).command.speed == 1.0
    assert run(c, 5.9).command.steer == pytest.approx(0.1)


def test_in_car_mode_the_mux_must_say_autonomous():
    c = core(require_autonomous=True)
    run(c, 0.0, start=True)
    assert c.state == 'waiting'
    run(c, 0.1, start=True, autonomous=True)
    assert c.state == 'running'
    out = run(c, 0.2, autonomous=None)
    assert c.state == 'aborted' and 'operator' in out.message


def test_releasing_the_motor_is_marked_once_in_the_recording():
    seq = mv.build_sequence({'sequence': [
        {'name': 'coast', 'type': 'coast', 'speed': 2.0, 'accel_duration': 1.0,
         'duration': 1.0}]}, 'sim', 0.33, coast=True)
    c = sf.RunnerCore(seq, LIMITS)
    events = []
    for i in range(0, 220):
        events += run(c, i * 0.01, start=(i == 0)).events
    assert [e['event'] for e in events] == ['start', 'release', 'end', 'done']
    assert events[1]['t'] == pytest.approx(1.0, abs=0.011)
