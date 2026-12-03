"""Shared helpers of the simulator scripts: team map files and the raceline."""
import math
import os
import signal
import subprocess
import time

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


def _ancestors():
    out, pid = set(), os.getpid()
    while pid > 1:
        out.add(pid)
        with open(f'/proc/{pid}/stat') as handle:
            pid = int(handle.read().rsplit(')', 1)[1].split()[1])
    return out


def _children():
    table = {}
    for entry in os.listdir('/proc'):
        if entry.isdigit():
            try:
                with open(f'/proc/{entry}/stat') as handle:
                    table.setdefault(int(handle.read().rsplit(')', 1)[1].split()[1]), []).append(int(entry))
            except OSError:
                pass
    return table


def descendants(pid):
    table, found, todo = _children(), [], [pid]
    while todo:
        for child in table.get(todo.pop(), []):
            found.append(child)
            todo.append(child)
    return found


def in_partition(partition):
    """Pids whose environment carries GZ_PARTITION=partition (everything a runner started)."""
    mine, found = _ancestors(), []
    for entry in os.listdir('/proc'):
        if entry.isdigit() and int(entry) not in mine:
            try:
                with open(f'/proc/{entry}/environ', 'rb') as handle:
                    if f'GZ_PARTITION={partition}'.encode() in handle.read().split(b'\0'):
                        found.append(int(entry))
            except OSError:
                pass
    return found


def terminate(pids, grace=3.0):
    """SIGTERM, then SIGKILL after `grace` seconds, for the pids that are still alive."""
    for sig, wait in ((signal.SIGTERM, grace), (signal.SIGKILL, 1.0)):
        for pid in pids:
            try:
                os.kill(pid, sig)
            except OSError:
                pass
        end = time.monotonic() + wait
        while time.monotonic() < end and any(os.path.exists(f'/proc/{pid}') for pid in pids):
            time.sleep(0.1)
        pids = [pid for pid in pids if os.path.exists(f'/proc/{pid}')]


def reap_descendants(grace=3.0):
    """Registered by the launch file at exit: a gz server or node that outlived the launch shutdown is stopped."""
    terminate(descendants(os.getpid()), grace)


def alive(group):
    try:
        os.killpg(group, 0)
        return True
    except ProcessLookupError:
        return False


def stop(process):
    """Stop a process group started by `start`: SIGINT (what Ctrl-C sends), then SIGTERM, then SIGKILL."""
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


class Processes:
    """Child processes of a runner. Leaving the block, also on Ctrl-C or SIGTERM, stops them and whatever is left in the run's Gazebo partition."""

    def __init__(self, partition):
        self.partition, self.items = partition, []

    def start(self, command, log, env):
        self.items.append(start(command, log, env))
        return self.items[-1]

    def __enter__(self):
        def interrupt(*_):
            raise KeyboardInterrupt
        self.previous = signal.signal(signal.SIGTERM, interrupt)
        return self

    def __exit__(self, *_):
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        for process in reversed(self.items):
            stop(process)
        terminate(in_partition(self.partition))
        signal.signal(signal.SIGTERM, self.previous)
        signal.signal(signal.SIGINT, signal.default_int_handler)
        return False
