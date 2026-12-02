#!/usr/bin/env python3
"""Run one closed-loop scenario: simulator, controller (mppi | ff), optional obstacle detection, recorder, stop, summary.

Arguments after `--` go to bringup.launch.py; --ctrl-arg values (key:=value) go to the controller.
"""
import argparse
import json
import os
import re
import signal
import subprocess
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import sim_common  # noqa: E402


def alive(group):
    try:
        os.killpg(group, 0)
        return True
    except ProcessLookupError:
        return False


def stop(process):
    for sig, wait in ((signal.SIGINT, 15.0), (signal.SIGTERM, 5.0), (signal.SIGKILL, 3.0)):
        if not alive(process.pid):
            break
        try:
            os.killpg(process.pid, sig)
        except ProcessLookupError:
            break
        end = time.monotonic() + wait
        while alive(process.pid) and time.monotonic() < end:
            process.poll()
            time.sleep(0.2)
    process.wait(timeout=10)


def start(command, log, env):
    with open(log, 'w') as handle:
        return subprocess.Popen(command, stdout=handle, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL,
                                env=env, start_new_session=True)


def controller_command(kind, name, ctrl_args):
    args = dict(a.split(':=', 1) for a in ctrl_args)
    ws = os.environ['UNICORN_WS']
    if kind == 'mppi':
        args = {'state_source': 'estimate', 'vehicle': 'SIM', 'use_sim_time': 'true', **args}
        return ['ros2', 'launch', 'unicorn_mppi', 'mppi.launch.py', f'map:={name}',
                *[f'{k}:={v}' for k, v in args.items()]]
    from ament_index_python.packages import get_package_share_directory
    config = os.path.join(get_package_share_directory('unicorn_control'), 'config', 'ff_controller.yaml')
    command = ['ros2', 'run', 'unicorn_control', 'ff_controller', '--ros-args', '--params-file', config,
               '-p', f'map:={name}', '-p', 'pose_topic:=/locest/odometry', '-p', 'use_sim_time:=true']
    for key, value in args.items():
        command += ['-p', f'{key}:={value}']
    return command


def main():
    argv = sys.argv[1:]
    launch_extra = argv[argv.index('--') + 1:] if '--' in argv else []
    argv = argv[:argv.index('--')] if '--' in argv else argv
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--out', required=True)
    ap.add_argument('--map', default='map_1127_1959')
    ap.add_argument('--controller', choices=('mppi', 'ff', 'none'), default='mppi')
    ap.add_argument('--ctrl-arg', action='append', default=[], metavar='KEY:=VALUE')
    ap.add_argument('--detect', action='store_true', help='run the team obstacle_node (needs the emulator or locest)')
    ap.add_argument('--laps', type=int, default=0)
    ap.add_argument('--duration-sim', type=float, default=0.0)
    ap.add_argument('--obstacles', default='')
    ap.add_argument('--no-wait', action='store_true')
    ap.add_argument('--settle', type=float, default=10.0, help='wall s between the simulator start and the controller start')
    ap.add_argument('--start-timeout', type=float, default=120.0)
    ap.add_argument('--start-s', type=float)
    ap.add_argument('--start-d', type=float, default=0.0)
    ap.add_argument('--timeout', type=float, default=900.0, help='wall s, hard limit')
    args = ap.parse_args(argv)

    launch = [f'map:={args.map}', *launch_extra]
    if args.obstacles:
        launch.append(f'obstacles:={os.path.abspath(args.obstacles)}')
    if args.start_s is not None:
        launch += [f'start_s:={args.start_s}', f'start_d:={args.start_d}']
    out = os.path.abspath(args.out)
    os.makedirs(os.path.dirname(out), exist_ok=True)
    env = sim_common.sim_env(f'scenario{os.getpid()}')
    processes, died, before = [], [], ''
    sim = start(['ros2', 'launch', 'unicorn_gz_bringup', 'bringup.launch.py', *launch], out + '.sim.log', env)
    processes.append(sim)
    try:
        if os.path.exists(out + '.json'):
            os.remove(out + '.json')
        time.sleep(args.settle)
        wait_ready(env, args.start_timeout)
        if args.detect:
            root = os.path.join(os.environ['UNICORN_WS'], 'maps')
            processes.append(start(['ros2', 'run', 'locest_ros', 'obstacle_node', '--ros-args', '-p', f'map:={args.map}',
                                    '-p', f'maps_root:={root}', '-p', 'use_sim_time:=true'], out + '.detect.log', env))
        if args.controller != 'none':
            processes.append(start(controller_command(args.controller, args.map, args.ctrl_arg), out + '.ctrl.log', env))
        recorder = ['ros2', 'run', 'unicorn_gz_bringup', 'run_recorder.py', '--map', args.map, '--out', out + '.json',
                    '--start-timeout', str(args.start_timeout)]
        if args.laps:
            recorder += ['--laps', str(args.laps)]
        if args.duration_sim:
            recorder += ['--duration-sim', str(args.duration_sim)]
        if args.obstacles:
            recorder += ['--obstacles', os.path.abspath(args.obstacles)]
        if args.no_wait:
            recorder += ['--no-wait']
        result = subprocess.run(recorder, capture_output=True, text=True, timeout=args.timeout, env=env)
        if result.returncode:
            sys.stderr.write(result.stdout[-2000:] + result.stderr[-2000:])
        with open(out + '.sim.log') as log:
            before = log.read().split('signal_handler(SIGINT')[0]
        died = re.findall(r'\[ERROR\] \[([\w.-]+)\]: process has died', before)
    finally:
        for process in reversed(processes):
            stop(process)

    if not os.path.exists(out + '.json'):
        raise SystemExit(f'no result; see {out}.sim.log (died: {died})')
    with open(out + '.json') as handle:
        data = json.load(handle)
    data['launch_args'] = launch
    data['controller'] = args.controller
    data['controller_args'] = args.ctrl_arg
    used = re.search(r'localization emulator: (preset .*)', before)
    data['localization_emulator'] = used.group(1) if used else None
    data['died_before_shutdown'] = died
    with open(out + '.json', 'w') as handle:
        json.dump(data, handle, indent=1)
    print(one_line(os.path.basename(out), data))


def wait_ready(env, timeout):
    """Block until the simulator publishes /sim/odom_truth."""
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        listing = subprocess.run(['ros2', 'topic', 'list'], capture_output=True, text=True, env=env).stdout
        if '/sim/odom_truth' in listing.split():
            time.sleep(5.0)
            return
        time.sleep(2.0)
    raise SystemExit('the simulator did not come up')


def one_line(name, d):
    if 'error' in d:
        return f"{name}: ERROR {d['error']}"
    lap = d.get('lap_time_s')
    text = f"{name}: sim {d['duration_s']:.0f}s rtf {d.get('real_time_factor', float('nan')):.2f}"
    text += (f" | laps {lap['count']} med {lap['median']:.3f} [{lap['min']:.3f},{lap['max']:.3f}]"
             if lap else ' | no full lap')
    text += (f" | lat {d['lat_err_mean']:.3f}/{d['lat_err_max']:.2f} | wall hit "
             f"{d['wall']['contact_events']} clr {1000 * d['wall']['min_clearance_m']:.0f}mm"
             f" | stalls {d['stalls']['count']} jumps {d['pose_jumps']}")
    if 'obstacle' in d:
        text += f" | obst hit {d['obstacle']['contact_events']} gap {d['obstacle']['min_gap_m']:.2f}"
    if 'estimate_error' in d:
        e = d['estimate_error']
        text += f" | est lat rms {100 * e['lateral_rms_m']:.1f}cm yaw rms {e['yaw_rms_deg']:.2f}deg"
    if 'mppi' in d:
        m = d['mppi']
        text += (f" | mppi solve {m['solve_ms']['median']:.1f}/{m['solve_ms']['p99']:.1f}ms ess "
                 f"{m['ess_ratio_median']:.3f} brake {m['braking_cycles']} {m['braking_reasons']}"
                 f" pred {m['prediction']}")
    if d.get('died_before_shutdown'):
        text += f" | DIED {d['died_before_shutdown']}"
    return text


if __name__ == '__main__':
    main()
