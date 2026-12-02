"""vehicle_params check [--vehicle NAME]   and   vehicle_params set FILE KEY VALUE [--comment TEXT]."""
import argparse
import json
import math
import os
import re
import sys

import yaml

from unicorn_vehicle_params import files

STATUSES = ('unmeasured', 'unverified', 'measured', 'fitted')
META_KEYS = ('status', 'measured_on', 'source', 'fit_error')


def check_meta(path, data):
    meta = (data or {}).get('meta')
    if not isinstance(meta, dict):
        return [f'{path}: no meta block']
    out = [f'{path}: meta.{k} missing' for k in META_KEYS if k not in meta]
    if meta.get('status') not in STATUSES:
        out.append(f'{path}: meta.status must be one of {"/".join(STATUSES)}, is {meta.get("status")!r}')
    return out


def check_vehicle(name):
    folder = files.vehicle_dir(name)
    problems = []
    tire_dir = os.path.join(folder, 'tires')
    sources = [os.path.join(folder, n) for n in ('vehicle.yaml', 'actuators.yaml')]
    if os.path.isdir(tire_dir):
        sources += sorted(os.path.join(tire_dir, n) for n in os.listdir(tire_dir) if n.endswith('.yaml'))
    for path in sources:
        try:
            problems += check_meta(path, files.load_yaml(path))
        except (RuntimeError, yaml.YAMLError) as error:
            problems.append(f'{path}: {error}')
    try:
        car = files.load_vehicle(name)
    except (RuntimeError, KeyError, yaml.YAMLError) as error:
        return problems + [f'{folder}: {error}']
    widest = max(car.vehicle['track_front'], car.vehicle['track_rear'])
    if car.vehicle['width_over_wheels'] < widest:
        problems.append(f'{folder}: width_over_wheels is narrower than the track')
    if not 0.0 < car.actuators['steering']['link_scale']:
        problems.append(f'{folder}: steering.link_scale must be positive')
    gate_min = -car.gate['max_steering_right']
    if car.steer_max <= 0.0 or gate_min >= 0.0:
        problems.append('cmd_gate.yaml: steering limits must be positive')
    return problems


KEY_LINE = re.compile(r'^( *)([A-Za-z0-9_/*.]+):(?=\s|$)(.*)$')


def split_comment(rest):
    text = rest.strip()
    if text and text[0] in '"\'':
        quote, i = text[0], 1
        while i < len(text) and text[i] != quote:
            i += 2 if text[i] == '\\' and quote == '"' else 1
        return text[:i + 1], text[i + 1:].strip()
    match = re.search(r'(^|\s)#', text)
    if not match:
        return text, ''
    return text[:match.start()].strip(), text[match.start():].strip()


def render_value(value):
    if value is None:
        return 'null'
    if isinstance(value, bool):
        return 'true' if value else 'false'
    if isinstance(value, (int, float)):
        if not math.isfinite(value):
            raise ValueError(f'not a finite number: {value}')
        return repr(value)
    return json.dumps(str(value), ensure_ascii=False)


def set_value(path, key, value, comment=None):
    """Replace the scalar at `key` ("tire.front.B") of a block-style yaml file; only that line changes."""
    path = os.path.realpath(path)
    with open(path, encoding='utf-8') as f:
        lines = f.read().split('\n')
    wanted, stack, found = key.split('.'), [], None
    for number, line in enumerate(lines):
        match = KEY_LINE.match(line)
        if not match or line.lstrip().startswith('#'):
            continue
        indent, name = len(match.group(1)), match.group(2)
        while stack and stack[-1][0] >= indent:
            stack.pop()
        stack.append((indent, name))
        if [n for _, n in stack] == wanted:
            found = (number, match)
            break
    if found is None:
        raise KeyError(f'{path}: no key "{key}"')
    number, match = found
    old, old_comment = split_comment(match.group(3))
    if old == '':
        raise KeyError(f'{path}: "{key}" is a section, not a value')
    new = f'{match.group(1)}{match.group(2)}: {render_value(value)}'
    kept = old_comment if comment is None else (f'# {comment}' if comment else '')
    if kept:
        new = f'{new:<30} {kept}'
    lines[number] = new
    text = '\n'.join(lines)
    node = yaml.safe_load(text)
    for part in wanted:
        node = node[part]
    if node != value:
        raise ValueError(f'{path}: writing "{key}" would read back as {node!r}')
    with open(path, 'w', encoding='utf-8') as f:
        f.write(text)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    sub = ap.add_subparsers(dest='command', required=True)
    p = sub.add_parser('check')
    p.add_argument('--vehicle', action='append')
    p = sub.add_parser('set')
    p.add_argument('file')
    p.add_argument('key')
    p.add_argument('value', help='yaml scalar: 3.2, null, true, or text')
    p.add_argument('--comment')
    args = ap.parse_args(argv)
    if args.command == 'set':
        parsed = yaml.safe_load(args.value)
        if not isinstance(parsed, (int, float, bool, type(None))):
            parsed = args.value
        set_value(args.file, args.key, parsed, args.comment)
        print(f'{args.file}: {args.key} = {parsed!r}')
        return 0
    failed = False
    for vehicle in args.vehicle or files.vehicle_names():
        for problem in check_vehicle(vehicle):
            print(f'ERROR {problem}', file=sys.stderr)
            failed = True
    if not failed:
        print('vehicle parameter files are consistent')
    return 1 if failed else 0


if __name__ == '__main__':
    sys.exit(main())
