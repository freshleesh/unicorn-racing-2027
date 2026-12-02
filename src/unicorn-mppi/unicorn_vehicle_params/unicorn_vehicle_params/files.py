"""Python counterpart of vehicle_dynamics/files.hpp: the one place that decides where vehicle files are."""
import os
from dataclasses import dataclass

import yaml

WHEELBASE_TOLERANCE = 1e-4


def workspace_root():
    ws = os.environ.get('UNICORN_WS', '')
    if not ws:
        raise RuntimeError('UNICORN_WS is not set: source unicorn.sh (vehicle files are read from '
                           '$UNICORN_WS/src/unicorn-mppi/config/<vehicle>/)')
    return ws


def vehicle_dir(name):
    return os.path.join(workspace_root(), 'src', 'unicorn-mppi', 'config', name)


def team_config_dir():
    return os.path.join(workspace_root(), 'src', 'unicorn_bringup', 'config')


def vehicle_names():
    root = os.path.join(workspace_root(), 'src', 'unicorn-mppi', 'config')
    return sorted(d for d in os.listdir(root) if os.path.isfile(os.path.join(root, d, 'vehicle.yaml')))


def load_yaml(path):
    try:
        with open(path, encoding='utf-8') as f:
            return yaml.safe_load(f)
    except OSError as error:
        raise RuntimeError(f'cannot read {path}: {error}') from error


def get(data, path, key):
    node = data
    for part in key.split('.'):
        if not isinstance(node, dict) or part not in node:
            raise KeyError(f'{path}: missing key {key}')
        node = node[part]
    return node


def ros_parameters(path):
    return load_yaml(path)['/**']['ros__parameters']


@dataclass
class VehicleFiles:
    name: str
    surface: str
    dir: str
    vehicle: dict
    actuators: dict
    tire: dict
    vesc: dict
    gate: dict

    @property
    def lf(self):
        return self.vehicle['cg_to_front']

    @property
    def lr(self):
        return self.vehicle['cg_to_rear']

    @property
    def wheelbase(self):
        return self.vesc['wheelbase']

    @property
    def steer_min(self):
        return -self.gate['max_steering_right']

    @property
    def steer_max(self):
        return self.gate['max_steering_left']

    @property
    def servo(self):
        return self.vesc['steering_angle_to_servo_gain'], self.vesc['steering_angle_to_servo_offset']

    @property
    def erpm(self):
        return self.vesc['speed_to_erpm_gain'], self.vesc['speed_to_erpm_offset']


def load_vehicle(name, surface='default', check_wheelbase=True):
    folder = vehicle_dir(name)
    out = VehicleFiles(
        name=name, surface=surface, dir=folder,
        vehicle=load_yaml(os.path.join(folder, 'vehicle.yaml')),
        actuators=load_yaml(os.path.join(folder, 'actuators.yaml')),
        tire=load_yaml(os.path.join(folder, 'tires', f'{surface}.yaml')),
        vesc=ros_parameters(os.path.join(team_config_dir(), 'vesc.yaml')),
        gate=ros_parameters(os.path.join(team_config_dir(), 'cmd_gate.yaml')))
    total = out.lf + out.lr
    if check_wheelbase and abs(total - out.wheelbase) > WHEELBASE_TOLERANCE:
        raise RuntimeError(f'{folder}/vehicle.yaml: cg_to_front + cg_to_rear = {total:.4f} differs from '
                           f'the wheelbase {out.wheelbase} in vesc.yaml')
    return out


def mounting(frame):
    """(xyz, rpy) of a sensor frame in base_link, from sensors_tf.yaml."""
    path = os.path.join(team_config_dir(), 'sensors_tf.yaml')
    t = load_yaml(path)['transforms'][frame]
    return ([t.get('x', 0.0), t.get('y', 0.0), t.get('z', 0.0)],
            [t.get('roll', 0.0), t.get('pitch', 0.0), t.get('yaw', 0.0)])
