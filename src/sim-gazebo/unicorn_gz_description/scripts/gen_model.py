#!/usr/bin/env python3
"""Expand unicorn_f110.sdf.xacro at launch time, with optional perturbations."""
import argparse
import hashlib
import os
import re
import subprocess
import sys
import xml.etree.ElementTree as ET

import yaml
from ament_index_python.packages import get_package_share_directory
from unicorn_vehicle_params import files


def vehicle_file_args(vehicle, surface):
    team = files.team_config_dir()
    values = {
        'vehicle': vehicle,
        'surface': surface,
        'vehicle_yaml': os.path.join(files.vehicle_dir(vehicle), 'vehicle.yaml'),
        'actuators_yaml': os.path.join(files.vehicle_dir(vehicle), 'actuators.yaml'),
        'sensors_tf_yaml': os.path.join(team, 'sensors_tf.yaml'),
        'cmd_gate_yaml': os.path.join(team, 'cmd_gate.yaml'),
    }
    missing = [f for f in values.values() if f.startswith('/') and not os.path.isfile(f)]
    if missing:
        raise SystemExit(f'gen_model: missing vehicle file(s) {missing}')
    return values


def check_inertias(path):
    for link in ET.parse(path).getroot().find('model').findall('link'):
        inertial = link.find('inertial')
        values = [float(inertial.find('mass').text)]
        values += [float(inertial.find('inertia').find(k).text) for k in ('ixx', 'iyy', 'izz')]
        if min(values) <= 0.0:
            raise SystemExit(f'gen_model: link {link.get("name")} has non-positive mass/inertia '
                             f'{values} -- the parameters are outside what the model supports')
        # a rigid body's principal moments obey the triangle inequality; Gazebo
        # refuses the whole model otherwise ("invalid inertia")
        ixx, iyy, izz = values[1:]
        if ixx + iyy < izz or ixx + izz < iyy or iyy + izz < ixx:
            raise SystemExit(f'gen_model: link {link.get("name")} inertia {values[1:]} breaks the '
                             'triangle inequality -- no rigid body has it')


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--perturbation', default='', help='yaml: {xacro_arg: value, ...}')
    ap.add_argument('--vehicle', default='SIM', help='folder under src/unicorn-mppi/config')
    ap.add_argument('--surface', default='default', help='tires/<surface>.yaml of that folder')
    ap.add_argument('overrides', nargs='*', help='key:=value')
    args = ap.parse_args()

    share = get_package_share_directory('unicorn_gz_description')
    xacro_file = os.path.join(share, 'xacro', 'unicorn_f110.sdf.xacro')
    with open(xacro_file) as f:
        known = set(re.findall(r'<xacro:arg\s+name="([^"]+)"', f.read()))

    values = vehicle_file_args(args.vehicle or 'SIM', args.surface or 'default')
    given = {}
    if args.perturbation:
        with open(args.perturbation) as f:
            given.update(yaml.safe_load(f) or {})
    for item in args.overrides:
        key, sep, value = item.partition(':=')
        if not sep:
            raise SystemExit(f'gen_model: expected key:=value, got "{item}"')
        if value != '':
            given[key] = value
    unknown = sorted(set(given) - known)
    if unknown:
        raise SystemExit(f'gen_model: unknown model argument(s) {unknown}')
    values.update({k: str(v).lower() if isinstance(v, bool) else str(v) for k, v in given.items()})

    cmd = ['xacro', xacro_file] + [f'{k}:={v}' for k, v in sorted(values.items())]
    sdf = subprocess.run(cmd, check=True, capture_output=True, text=True).stdout
    cache = os.path.expanduser('~/.cache/unicorn_gz/models')
    os.makedirs(cache, exist_ok=True)
    out = os.path.join(cache, f'{values.get("model_name", "unicorn_f110")}_'
                       f'{hashlib.sha1(sdf.encode()).hexdigest()[:16]}.sdf')
    with open(out, 'w') as f:
        f.write(sdf)
    check_inertias(out)
    if given:
        sys.stderr.write(f'[gen_model] perturbed: {given}\n')
    sys.stdout.write(out)


if __name__ == '__main__':
    main()
