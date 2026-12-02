import datetime
import json
import os
import subprocess

from ament_index_python.packages import get_package_share_directory
from unicorn_identification import analysis, data, plots, proposal
import unicorn_identification_vd as vd
from unicorn_vehicle_params import files
import yaml


def _yaml(path):
    with open(path, encoding='utf-8') as handle:
        return yaml.safe_load(handle)


def load_parameters(vehicle, surface):
    vp, tp, ap = vd.load(vehicle, surface)
    car = files.load_vehicle(vehicle, surface)
    link = car.actuators['steering']
    servo = {'delay': ap.steer_delay, 'tau': ap.steer_tau, 'rate': vp.sv_max, 'gain': 1.0, 'offset': 0.0}
    speed = {'tau_accel': ap.speed_tau_accel, 'tau_decel': ap.speed_tau_decel,
             'accel_limit': ap.accel_limit, 'decel_limit': ap.decel_limit}
    resistance = {k: float((car.actuators.get('resistance') or {}).get(k, 0.0))
                  for k in ('rolling_accel', 'drag')}
    return vp, tp, servo, speed, resistance, (link['link_scale'], link['link_offset'])


def truth_of(plant, surface, command_delay):
    """What the simulated car really does (reports only); the steering mapping is its link."""
    _, tp, servo, speed, resistance, link = load_parameters(plant, surface)
    servo.update(delay=servo['delay'] + command_delay, gain=link[0], offset=link[1])
    tyre = files.load_vehicle(plant, surface).tire['tire']
    return {'servo': servo, 'speed': speed, 'resistance': resistance, 'kx': tp.kx,
            'tyres': {a: {k: float(tyre[a][k]) for k in 'BCDE'} for a in ('front', 'rear')},
            'folder': plant}


def bag_meta(bag):
    messages = data.read_bag(bag, ['/ident/meta'])['/ident/meta']
    return json.loads(messages[-1][1].data) if messages else {}


def bag_mode(bag, meta):
    if meta.get('mode'):
        return meta['mode']
    gt = data.read_bag(bag, ['/sim/gt_state'])['/sim/gt_state']
    return 'sim' if gt else 'car'


def run_smoother(bag, out_prefix, vehicle, surface, command_delay, pose_config=None, workspace=None):
    share = os.path.join(get_package_share_directory('unicorn_state_estimation'), 'config')
    command = ['ros2', 'run', 'unicorn_state_estimation', 'state_smoother', '--ros-args',
               '--params-file', os.path.join(share, 'state_estimator.yaml')]
    if pose_config:
        command += ['--params-file', pose_config]
    command += ['-p', f'vehicle:={vehicle}', '-p', f'surface:={surface}',
                '-p', f'command.apply_delay:={float(command_delay)}', '-p', f'bag:={bag}',
                '-p', f'out:={out_prefix}']
    env = dict(os.environ, UNICORN_WS=workspace) if workspace else None
    done = subprocess.run(command, capture_output=True, text=True, env=env)
    with open(out_prefix + '_smoother.log', 'w', encoding='utf-8') as handle:
        handle.write(done.stdout + done.stderr)
    if done.returncode != 0 or not os.path.isfile(out_prefix + '_smoothed.csv'):
        raise RuntimeError(f'state_smoother failed on {bag}: see {out_prefix}_smoother.log\n'
                           + (done.stdout + done.stderr)[-1500:])
    return out_prefix + '_smoothed.csv'


def run(bags, vehicle, out, surface='default', mode='full', drive_force='wheel', perturb=None,
        servo_from=None, write=False, write_vesc=False, sim_vehicle=None, pose_config=None,
        n_boot=300, command_delay=None, log=print):
    if write_vesc and not write:
        raise ValueError('write_vesc needs write')
    if write and (perturb or drive_force != 'wheel'):
        raise ValueError('write:=true is not allowed with perturb or a comparison drive_force')
    folder = files.vehicle_dir(vehicle)
    os.makedirs(os.path.join(out, 'smoother'), exist_ok=True)
    workspace = None
    saved = os.environ.get('UNICORN_WS')
    if perturb:
        workspace = proposal.perturbed_workspace(vehicle, perturb, os.path.join(out, 'perturbed_ws'))
        os.environ['UNICORN_WS'] = workspace
    try:
        vp, tp, servo, speed, resistance, _ = load_parameters(vehicle, surface)
        car = files.load_vehicle(vehicle, surface)
    finally:
        if saved is None:
            os.environ.pop('UNICORN_WS', None)
        else:
            os.environ['UNICORN_WS'] = saved
    runs, metas, delays = [], [], []
    for number, bag in enumerate(bags):
        meta = bag_meta(bag)
        delay = meta.get('gz_command_delay') or command_delay or 0.0
        delays.append(delay)
        log(f'smoothing {bag}')
        smoothed = run_smoother(bag, os.path.join(out, 'smoother', f'bag{number}'), vehicle, surface,
                                delay, pose_config, workspace)
        loaded = data.load_run(bag, smoothed, erpm=car.erpm)
        loaded.name = os.path.basename(bag.rstrip('/')) or f'bag{number}'
        runs.append(loaded)
        metas.append(meta)

    driver = {'gain': car.servo[0], 'offset': car.servo[1]}
    truth = None
    plant = sim_vehicle or next((m.get('sim_vehicle') for m in metas if m.get('sim_vehicle')), None)
    if plant:
        truth = truth_of(plant, surface, delays[0])
    context = analysis.Context(vp=vp, tp=tp, servo=servo, speed=speed, resistance=resistance,
                               limits=(vp.s_min, vp.s_max), v_switch=vp.v_switch, truth=truth)
    earlier = None
    if servo_from:
        with open(servo_from, encoding='utf-8') as handle:
            earlier = json.load(handle)
    results, arrays = analysis.analyse(
        runs, context, mode=mode, drive_force=drive_force, servo_from=earlier, n_boot=n_boot, log=log,
        extra_delay=delays[0] - ((earlier or {}).get('info', {}).get('command_delay') or 0.0))
    date = next((m['date'][:10] for m in metas if m.get('date')), datetime.date.today().isoformat())
    results['info'] = {
        'fit_mode': mode, 'bags': list(bags), 'date': date, 'vehicle': vehicle, 'surface': surface,
        'perturb': perturb, 'drive_force': drive_force, 'servo_from': servo_from,
        'command_delay': delays[0], 'driver_calibration': driver,
        'segments': {r.name: [s.name for s in r.segments] for r in runs}}
    analysis.save(out, results, arrays)
    proposal.propose(folder, surface, results, driver, out)
    changed = []
    if write:
        vesc_file = os.path.join(files.team_config_dir(), 'vesc.yaml') if write_vesc else None
        changed = [os.path.realpath(p) for p in proposal.apply(folder, surface, results, vesc_file, driver)]
    with open(os.path.join(out, 'report.md'), 'w', encoding='utf-8') as handle:
        handle.write(report(results, changed))
    return results, changed


def report(results, changed):
    info = results['info']
    lines = ['# Identification fit', '',
             f'- mode: {info["fit_mode"]}, drive force: {info["drive_force"]}',
             f'- priors: config/{info["vehicle"]}/ (surface {info["surface"]})',
             '- bags: ' + ', '.join(info['bags'])]
    if info.get('perturb'):
        lines.append(f'- vehicle values deliberately wrong: {info["perturb"]}')
    if info.get('servo_from'):
        lines.append(f'- actuators taken from {info["servo_from"]}')
    if results.get('truth'):
        lines.append(f'- sim truth (report only): config/{results["truth"]["folder"]}/')
    lines += ['', '## Parameters', '',
              '| parameter | prior | fitted | 95 % interval | truth | change % | |',
              '|---|---|---|---|---|---|---|']
    lines += ['| ' + ' | '.join(row) + ' |' for row in plots.summary_rows(results)]
    notes = []
    for group in ('servo', 'speed', 'resistance', 'kx'):
        notes += [f'- {group}.{k}: {v}' for k, v in results[group]['notes'].items()]
    for axle, fit in results['tyres'].items():
        notes += [f'- {axle}.{k}: {v}' for k, v in fit['notes'].items()]
    if notes:
        lines += ['', '## Not identifiable / caution', ''] + notes
    lines += ['', '## Tyre curves', '',
              '| axle | samples | 99 % slip [rad] | rmse Fy/Fz | peak | peak slip [rad] | '
              'curve max error vs truth | prior curve error |',
              '|---|---|---|---|---|---|---|---|']
    for axle, fit in results['tyres'].items():
        truth = fit.get('against_truth') or {}
        peak_alpha = '-' if fit['peak_alpha'] is None else f'{fit["peak_alpha"]:.3f}'
        error = f'{truth["curve_max_error"]:.3f}' if truth else '-'
        prior = f'{truth["prior_curve_max_error"]:.3f}' if truth else '-'
        lines.append(f'| {axle} | {fit["n"]} | {fit["alpha_range"]:.3f} | {fit["rmse"]:.3f} '
                     f'| {fit["peak"]:.3f} | {peak_alpha} | {error} | {prior} |')
    if results.get('drive_force_comparison'):
        lines += ['', '## Drive-force handling', '',
                  '| variant | axle | peak | stiffness | curve max error vs truth |',
                  '|---|---|---|---|---|']
        for variant, axles in results['drive_force_comparison'].items():
            for axle, fit in axles.items():
                truth = fit.get('against_truth')
                error = f'{truth["curve_max_error"]:.3f}' if truth else '-'
                lines.append(f'| {variant} | {axle} | {fit["peak"]:.3f} | '
                             f'{fit["stiffness"]:.2f} | {error} |')
    if results['kinematic_inversion']:
        lines += ['', '## Kinematic steering inversion, atan(L r / v)', '',
                  '| segment | speed | rmse vs servo model | rmse vs true angle | '
                  'servo model vs true angle |', '|---|---|---|---|---|']
        for row in results['kinematic_inversion']:
            lines.append('| {segment} | {speed:.2f} | {0:.4f} | {1} | {2} |'.format(
                row['rmse_vs_model'],
                f'{row["rmse_vs_truth"]:.4f}' if 'rmse_vs_truth' in row else '-',
                f'{row["model_rmse_vs_truth"]:.4f}' if 'model_rmse_vs_truth' in row else '-',
                segment=row['segment'], speed=row['speed']))
    effective = results['servo'].get('effective_truth')
    if effective:
        lines += ['', 'Servo fitted to the TRUE wheel angle (delay as the recording sees '
                  'it): ' + ', '.join(f'{k} {v:.4g}' for k, v in effective.items())]
    lines += ['', '## Files', '', '- figures: figures/1_tyres.png ... 5_summary.png '
              '(redraw: ros2 run unicorn_identification ident_plot.py <this folder>)',
              '- results.json, data.npz', '- proposed/: the vehicle folder as write:=true '
              'would leave it, and vesc_proposal.yaml (the same steering mapping as a vesc.yaml change)']
    if changed:
        lines += ['', '**written:**'] + [f'- {p}' for p in changed]
    else:
        lines += ['', 'Nothing was written to config/ (write:=false).']
    return '\n'.join(lines) + '\n'
