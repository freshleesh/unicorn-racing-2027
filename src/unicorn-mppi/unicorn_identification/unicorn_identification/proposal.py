"""Proposals and the write path: only identified values are written; comments and meta are kept."""
import os
import shutil

import yaml

from unicorn_vehicle_params import files
from unicorn_vehicle_params.cli import set_value

ACTUATOR_KEYS = {
    'servo': {'delay': 'steering.delay', 'tau': 'steering.tau', 'rate': 'steering.rate_max'},
    'speed': {k: f'speed.{k}' for k in ('tau_accel', 'tau_decel', 'accel_limit', 'decel_limit')},
    'resistance': {k: f'resistance.{k}' for k in ('rolling_accel', 'drag')},
}
VESC_GAIN = '/**.ros__parameters.steering_angle_to_servo_gain'
VESC_OFFSET = '/**.ros__parameters.steering_angle_to_servo_offset'
PERTURB = {'mass': 'mass', 'inertia': 'yaw_inertia', 'cg_front': 'cg_to_front'}
SOURCES = ('vehicle.yaml', 'actuators.yaml')


def significant(value, digits=5):
    return float(f'{value:.{digits}g}')


def _source(results, fixed):
    info = results['info']
    text = (f'identification ({info["fit_mode"]}): bags '
            + ', '.join(os.path.basename(b.rstrip('/')) for b in info['bags']))
    if fixed:
        text += '; not identifiable, kept: ' + ', '.join(fixed)
    return text


def _meta(path, results, fixed, error):
    for key, value in (('status', 'fitted'), ('measured_on', results['info']['date']),
                       ('source', _source(results, fixed)), ('fit_error', significant(error, 4))):
        set_value(path, f'meta.{key}', value)


def steering_link(results):
    """(scale, offset) of the wheel angle against the commanded angle, or None when not identified."""
    servo = results['servo']
    if servo['identified'].get('gain') and servo['identified'].get('offset'):
        return servo['values']['gain'], servo['values']['offset']
    return None


def vesc_calibration(results, driver):
    """vesc.yaml servo gain/offset that would make the wheel angle equal the command (link 1, 0)."""
    link = steering_link(results)
    if link is None:
        return None
    k, d0 = link
    return {'gain': significant(driver['gain'] / k, 6),
            'offset': significant(driver['offset'] - driver['gain'] * d0 / k, 6)}


def apply(folder, surface, results, vesc_file=None, driver=None):
    """Write into a vehicle folder. With vesc_file the mapping goes to vesc.yaml and the link stays 1/0."""
    changed = []
    actuators = os.path.join(folder, 'actuators.yaml')
    writes, fixed = [], []
    for group, keys in ACTUATOR_KEYS.items():
        fit = results[group]
        for name, key in keys.items():
            if fit['identified'].get(name):
                writes.append((key, significant(fit['values'][name])))
            else:
                fixed.append(key)
    link = steering_link(results)
    if link is not None and vesc_file is None:
        writes += [('steering.link_scale', significant(link[0], 6)),
                   ('steering.link_offset', significant(link[1], 6))]
    elif link is not None:
        writes += [('steering.link_scale', 1.0), ('steering.link_offset', 0.0)]
    if writes:
        for key, value in writes:
            set_value(actuators, key, value)
        _meta(actuators, results, fixed, results['servo'].get('rmse') or results['speed'].get('rmse') or 0.0)
        changed.append(actuators)

    tire = os.path.join(folder, 'tires', f'{surface}.yaml')
    writes, fixed, errors = [], [], []
    for axle, fit in results['tyres'].items():
        for name in ('B', 'C', 'D', 'E'):
            if fit['identified'].get(name):
                writes.append((f'tire.{axle}.{name}', significant(fit['values'][name], 6)))
            else:
                fixed.append(f'{axle}.{name}')
        if any(fit['identified'].values()):
            errors.append(fit['rmse'])
    if results['kx']['identified'].get('kx'):
        writes.append(('tire.kx', significant(results['kx']['values']['kx'])))
    else:
        fixed.append('kx')
    fixed.append('mu')
    if errors:
        for key, value in writes:
            set_value(tire, key, value)
        _meta(tire, results, fixed, sum(errors) / len(errors))
        changed.append(tire)

    if vesc_file is not None:
        calibration = vesc_calibration(results, driver)
        if calibration is not None:
            note = f'fitted {results["info"]["date"]} ({_source(results, [])})'
            set_value(vesc_file, VESC_GAIN, calibration['gain'], comment=note)
            set_value(vesc_file, VESC_OFFSET, calibration['offset'], comment=note)
            changed.append(vesc_file)
    return changed


def propose(folder, surface, results, driver, out):
    """Copy of the vehicle folder as write:=true would leave it, plus vesc_proposal.yaml."""
    target = os.path.join(out, 'proposed', os.path.basename(os.path.normpath(folder)))
    if os.path.isdir(target):
        shutil.rmtree(target)
    os.makedirs(os.path.dirname(target), exist_ok=True)
    for name in (*SOURCES, os.path.join('tires', f'{surface}.yaml')):
        os.makedirs(os.path.dirname(os.path.join(target, name)), exist_ok=True)
        shutil.copyfile(os.path.join(folder, name), os.path.join(target, name))
    apply(target, surface, results)
    calibration = vesc_calibration(results, driver)
    if calibration is not None:
        with open(os.path.join(target, 'vesc_proposal.yaml'), 'w', encoding='utf-8') as handle:
            yaml.safe_dump({'note': 'alternative to steering.link_* in actuators.yaml: put these in '
                                    'src/unicorn_bringup/config/vesc.yaml and keep the link at 1/0',
                            'steering_angle_to_servo_gain': calibration['gain'],
                            'steering_angle_to_servo_offset': calibration['offset']},
                           handle, sort_keys=False)
    return target


def perturbed_vehicle(folder, text, out):
    source = os.path.join(folder, 'vehicle.yaml')
    with open(source) as handle:
        values = yaml.safe_load(handle)
    if os.path.realpath(source) != os.path.realpath(out):
        shutil.copyfile(source, out)
    for item in text.split(','):
        name, _, factor = item.partition('=')
        if name not in PERTURB:
            raise ValueError(f'perturb: {", ".join(PERTURB)} (factors), not {item!r}')
        key = PERTURB[name]
        set_value(out, key, values[key] * float(factor))
        if key == 'cg_to_front':
            wheelbase = values['cg_to_front'] + values['cg_to_rear']
            set_value(out, 'cg_to_rear', wheelbase - values[key] * float(factor))
    return out


def perturbed_workspace(vehicle, text, out):
    """A throw-away $UNICORN_WS whose `vehicle` folder has the perturbed vehicle.yaml; team files are linked."""
    config = os.path.join(out, 'src', 'unicorn-mppi', 'config')
    os.makedirs(config, exist_ok=True)
    folder = os.path.join(config, vehicle)
    if os.path.isdir(folder):
        shutil.rmtree(folder)
    shutil.copytree(files.vehicle_dir(vehicle), folder)
    perturbed_vehicle(folder, text, os.path.join(folder, 'vehicle.yaml'))
    link = os.path.join(out, 'src', 'unicorn_bringup')
    if not os.path.islink(link):
        os.symlink(os.path.join(files.workspace_root(), 'src', 'unicorn_bringup'), link)
    return out
