#!/usr/bin/env python3
"""Fit the actuators and tyres from recorded maneuver bags; the proposal goes to <out>/proposed, --write also writes config/<vehicle>/."""
import argparse
import os
import sys

from unicorn_identification import pipeline, plots


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--bag', nargs='+', required=True)
    ap.add_argument('--vehicle', required=True, help='folder under src/unicorn-mppi/config (the priors)')
    ap.add_argument('--surface', default='default')
    ap.add_argument('--out', required=True)
    ap.add_argument('--mode', choices=('full', 'track'), default='full')
    ap.add_argument('--drive-force', choices=('wheel', 'small_ax', 'none'), default='wheel')
    ap.add_argument('--perturb', help='e.g. mass=1.1,inertia=1.1,cg_front=1.1')
    ap.add_argument('--servo-from', help='results.json of an earlier fit: its actuators')
    ap.add_argument('--sim-vehicle', help='(sim bags without /ident/meta) truth folder')
    ap.add_argument('--pose-config', help='estimator yaml of the localisation, if not default')
    ap.add_argument('--command-delay', type=float, help='extra command latency [s] of bags '
                    'without /ident/meta')
    ap.add_argument('--bootstrap', type=int, default=300)
    ap.add_argument('--write', action='store_true',
                    help='write the identified values into config/<vehicle>/')
    ap.add_argument('--write-vesc', action='store_true',
                    help='with --write: put the steering mapping into src/unicorn_bringup/config/vesc.yaml '
                    '(link back to 1/0) instead of steering.link_* in actuators.yaml')
    ap.add_argument('--plot', action='store_true', help='also show the figures')
    args = ap.parse_args()
    results, changed = pipeline.run(
        args.bag, args.vehicle, args.out, surface=args.surface, mode=args.mode,
        drive_force=args.drive_force, perturb=args.perturb, servo_from=args.servo_from,
        write=args.write, write_vesc=args.write_vesc, sim_vehicle=args.sim_vehicle,
        pose_config=args.pose_config, n_boot=args.bootstrap, command_delay=args.command_delay,
        log=lambda text: print(f'[fit] {text}', flush=True))
    print(pipeline.report(results, changed))
    plots.render(args.out, show=args.plot)
    print(f'[fit] report, figures and proposed files: {os.path.abspath(args.out)}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
