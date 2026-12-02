"""Shared helpers of the simulator scripts: team map files and the raceline."""
import math
import os

import numpy as np
import yaml


def maps_root():
    root = os.environ.get('UNICORN_WS', '')
    if not root:
        raise RuntimeError('UNICORN_WS is not set: source unicorn.sh')
    return os.path.join(root, 'maps')


def sim_env(partition):
    """Environment of the simulator processes: isolated loopback ROS domain 67 and a private Gazebo partition."""
    root = os.environ.get('UNICORN_WS', '')
    if not root:
        raise RuntimeError('UNICORN_WS is not set: source unicorn.sh')
    return dict(os.environ, ROS_DOMAIN_ID='67', GZ_IP='127.0.0.1', GZ_PARTITION=partition,
                CYCLONEDDS_URI='file://' + os.path.join(root, 'src', 'sim-gazebo', 'cyclonedds_sim.xml'))


def map_dir(name):
    return os.path.join(maps_root(), name)


def load_raceline(name):
    """Columns of maps/<map>/raceline/raceline.csv plus the closed-loop length and the start line."""
    table = np.genfromtxt(os.path.join(map_dir(name), 'raceline', 'raceline.csv'),
                          delimiter=',', names=True)
    xy = np.column_stack([table['x_m'], table['y_m']])
    if len(xy) > 2 and np.hypot(*(xy[0] - xy[-1])) < 1e-3:
        table, xy = table[:-1], xy[:-1]
    s = table['s_m']
    step = float(np.median(np.diff(s)))
    heading = math.atan2(xy[1, 1] - xy[0, 1], xy[1, 0] - xy[0, 0])
    return {'xy': xy, 's': s, 'psi': table['psi_rad'], 'vx': table['vx_mps'],
            'd_left': table['d_left'], 'd_right': table['d_right'],
            'length': float(s[-1] + step), 'line': (xy[0, 0], xy[0, 1], heading)}


def spawn_pose(raceline, s=0.0, d=0.0, yaw_offset=0.0):
    k = int(np.argmin(np.abs(raceline['s'] - s)))
    psi = float(raceline['psi'][k])
    return (float(raceline['xy'][k, 0] - d * math.sin(psi)),
            float(raceline['xy'][k, 1] + d * math.cos(psi)), psi + yaw_offset)


def load_grid(name):
    """(occupied boolean array with row 0 at the bottom, resolution, origin x, origin y) of the map's pgm."""
    import cv2
    path = os.path.join(map_dir(name), 'grid', f'{name}.yaml')
    with open(path) as handle:
        meta = yaml.safe_load(handle)
    image = cv2.imread(os.path.join(os.path.dirname(path), meta['image']), cv2.IMREAD_UNCHANGED)
    if image.ndim == 3:
        image = image[:, :, 0]
    shade = image.astype(float) / 255.0
    if int(meta.get('negate', 0)) == 0:
        shade = 1.0 - shade
    occupied = (shade > float(meta.get('occupied_thresh', 0.65)))[::-1]
    return occupied, float(meta['resolution']), float(meta['origin'][0]), float(meta['origin'][1])
