#!/usr/bin/env python3
"""Identification in the simulator: record the maneuvers on a flat world with a test car, then fit.

The simulator runs --sim-vehicle (default SIM_IDTEST, known truth); the estimator, the runner and the fit start from --vehicle (default SIM).
"""
import argparse
import datetime
import json
import os
import subprocess
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import sim_common  # noqa: E402
from run_scenario import wait_ready  # noqa: E402


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--action', choices=('record', 'fit', 'record_and_fit'), default='record_and_fit')
    ap.add_argument('--vehicle', default='SIM', help='priors of the fit, and what the estimator believes')
    ap.add_argument('--sim-vehicle', default='SIM_IDTEST')
    ap.add_argument('--surface', default='default')
    ap.add_argument('--bag', default='', help='record: new directory; fit: one or more, comma separated')
    ap.add_argument('--out', default='')
    ap.add_argument('--preset', default='moderate')
    ap.add_argument('--seed', default='1')
    ap.add_argument('--command-delay', default='0.0', help='[s] latency added to every command in the simulator')
    ap.add_argument('--maneuvers', default='')
    ap.add_argument('--write', action='store_true')
    ap.add_argument('--write-vesc', action='store_true')
    ap.add_argument('--fit-arg', action='append', default=[], metavar='ARG', help='passed to ident_fit.py')
    ap.add_argument('--gzgui', default='false')
    args = ap.parse_args()

    bags = [os.path.abspath(os.path.expanduser(b)) for b in args.bag.split(',') if b]
    if args.action != 'fit':
        if len(bags) > 1:
            raise SystemExit('record takes one bag directory')
        if not bags:
            bags = [os.path.expanduser('~/ident_bags/sim_' + datetime.datetime.now().strftime('%Y%m%d_%H%M%S'))]
        if os.path.exists(bags[0]):
            raise SystemExit(f'{bags[0]} exists: choose a new bag directory')
        os.makedirs(os.path.dirname(bags[0]), exist_ok=True)
    elif not bags:
        raise SystemExit('--action fit needs --bag')
    out = os.path.abspath(os.path.expanduser(args.out)) if args.out else bags[0] + '_fit'
    partition = f'ident{os.getpid()}'
    env = sim_common.sim_env(partition)

    if args.action != 'fit':
        worlds = subprocess.run(['ros2', 'pkg', 'prefix', 'unicorn_gz_worlds'], capture_output=True, text=True,
                                env=env).stdout.strip()
        flat = os.path.join(worlds, 'share', 'unicorn_gz_worlds', 'worlds', 'sensors_1ms.sdf')
        with sim_common.Processes(partition) as processes:
            processes.start(['ros2', 'launch', 'unicorn_gz_bringup', 'bringup.launch.py', f'world:={flat}',
                             f'vehicle:={args.sim_vehicle}', f'surface:={args.surface}', f'preset:={args.preset}',
                             f'seed:={args.seed}', f'command_delay:={args.command_delay}', f'gzgui:={args.gzgui}',
                             'spawn_x:=0', 'spawn_y:=0', 'spawn_yaw:=0', 'detect:=false'], bags[0] + '.sim.log', env)
            wait_ready(env, 180.0)
            meta = json.dumps({'mode': 'sim', 'vehicle': args.vehicle, 'sim_vehicle': args.sim_vehicle,
                               'surface': args.surface, 'localization_preset': args.preset,
                               'command_delay': float(args.command_delay)})
            record = ['ros2', 'launch', 'unicorn_identification', 'identification.launch.py', 'mode:=sim',
                      f'vehicle:={args.vehicle}', 'auto_start:=true', f'bag:={bags[0]}', f'meta:={meta}',
                      'coast_topic:=/sim/coast', 'use_sim_time:=true']
            if args.maneuvers:
                record.append(f'maneuvers:={os.path.abspath(args.maneuvers)}')
            runner = processes.start(record, bags[0] + '.record.log', env)
            while runner.poll() is None:
                time.sleep(2.0)
            print(f'recorded {bags[0]} (exit {runner.returncode})')
    if args.action == 'record':
        return 0
    fit = ['ros2', 'run', 'unicorn_identification', 'ident_fit.py', '--bag', *bags, '--vehicle', args.vehicle,
           '--surface', args.surface, '--out', out, *args.fit_arg]
    if args.write:
        fit.append('--write')
    if args.write_vesc:
        fit.append('--write-vesc')
    return subprocess.run(fit, env=env).returncode


if __name__ == '__main__':
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        sys.exit('interrupted: simulator and nodes stopped')
