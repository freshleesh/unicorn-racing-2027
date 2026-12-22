"""Make the lanes of a map offline: parallel to its centerline, as offsets from its raceline.

    ros2 run unicorn_lane_changer make_lanes map_1127_1959 [--count 5] [--clearance 0.29]

Input : maps/<map>/raceline/{raceline.csv, global_waypoints.json, track_mask.png, speed_profile.yaml}, maps/<map>/grid/
Output: maps/<map>/raceline/lanes/{lane_1..N.csv (raceline.csv columns + d_m), corridor.csv, lanes.yaml, lanes.png}
"""
import argparse
import importlib.util
import json
import os
import sys

import numpy as np
import yaml

from unicorn_lane_changer.geometry import BaseLine, curvature, heading, read_line, steps, write_line
from unicorn_lane_changer.lane_optimizer import DistanceField, make_lanes, wall_offsets
from unicorn_lane_changer.lane_set import digest, write_corridor


def load_free(map_dir, name):
    """(drivable cells with the bottom row first, resolution, origin): free in the grid and in the track mask."""
    from PIL import Image
    grid = os.path.join(map_dir, 'grid')
    with open(os.path.join(grid, f'{name}.yaml')) as handle:
        meta = yaml.safe_load(handle)
    image = np.array(Image.open(os.path.join(grid, meta['image'])).convert('L'))
    free = image >= 128 if not meta.get('negate', 0) else image < 128
    mask = np.array(Image.open(os.path.join(map_dir, 'raceline', 'track_mask.png')).convert('L')) >= 128
    if mask.shape != free.shape:
        raise RuntimeError(f'track_mask.png {mask.shape} and the grid {free.shape} differ in size')
    return np.flipud(free & mask), float(meta['resolution']), meta['origin']


def load_center(raceline_dir):
    """Points of the centerline that tools/raceline/make_raceline.py found."""
    with open(os.path.join(raceline_dir, 'global_waypoints.json')) as handle:
        points = json.load(handle)['centerline_waypoints']['wpnts']
    return np.array([[p['x_m'], p['y_m']] for p in points])


def team_speed_profile(workspace):
    path = os.path.join(workspace, 'tools', 'raceline', 'speed_profile.py')
    spec = importlib.util.spec_from_file_location('team_speed_profile', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def speed(team, settings, xy, width):
    """The profile of tools/raceline/speed_profile.py with the settings the map's raceline was made with."""
    kappa, ds = curvature(xy), steps(xy)
    s = np.concatenate([[0.0], np.cumsum(ds)[:-1]])
    narrow = width < settings['narrow_width']
    if narrow.any():
        gap = np.abs(s[:, None] - s[narrow][None, :])
        narrow = np.minimum(gap, ds.sum() - gap).min(axis=1) <= settings['narrow_pad']
    steer = None
    if settings.get('steer_margin', 0.0) > 0.0:
        steer = team.steer_cap(kappa, 0.33, settings['understeer_d'], settings['a_max'], settings['c_right'],
                               settings['steer_left'], settings['steer_right'], settings['steer_margin'])
    v, ax, _, _ = team.profile(
        kappa, ds, np.zeros(len(xy)), settings['a_y'], settings['a_acc'], settings['a_dec'], settings['v_max'],
        settings['err_per_mps'], settings['v_proven'], narrow=narrow, v_narrow=settings['v_narrow'],
        tight_kappa=settings.get('tight_kappa', 0.0), v_tight=settings.get('v_tight', 0.0), v_steer=steer)
    return v, ax, float(np.sum(ds / v))


def plot(path, free, resolution, origin, base, offsets, title):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(9, 9))
    ax.imshow(free, cmap='gray', origin='lower', vmin=-0.5, vmax=1, extent=[
        origin[0], origin[0] + free.shape[1] * resolution, origin[1], origin[1] + free.shape[0] * resolution])
    ax.plot(*np.vstack([base.xy, base.xy[:1]]).T, 'k--', lw=1, label='raceline')
    for i, d in enumerate(offsets):
        xy = base.points(d)
        ax.plot(*np.vstack([xy, xy[:1]]).T, lw=1.2, label=f'lane {i + 1}')
    low, high = base.xy.min(axis=0) - 1.5, base.xy.max(axis=0) + 1.5
    ax.set(xlim=(low[0], high[0]), ylim=(low[1], high[1]), aspect='equal', title=title)
    ax.legend(loc='upper right', fontsize=8)
    fig.savefig(path, dpi=100, bbox_inches='tight')
    plt.close(fig)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('map')
    ap.add_argument('--count', type=int, default=5)
    ap.add_argument('--clearance', type=float, default=0.29,
                    help='[m] rear axle centre to the track mask edge; covers 0.12 m half width, the front corner '
                         'that swings out in bends and the tracking error')
    ap.add_argument('--kappa-max', type=float, default=0.9,
                    help='[1/m] raised to the raceline maximum when that is higher')
    ap.add_argument('--weight', type=float, default=100.0,
                    help='[1/m^4] pull towards the parallel line against low curvature; only bends shorter than '
                         'weight^(-1/4) m are smoothed out')
    ap.add_argument('--slope', type=float, default=1.0, help='how fast the corridor may widen, m per m')
    a = ap.parse_args(argv)
    if a.count < 2:
        ap.error('--count must be at least 2')
    workspace = os.environ.get('UNICORN_WS')
    if not workspace:
        sys.exit('UNICORN_WS is not set: source unicorn.sh')
    map_dir = os.path.join(workspace, 'maps', a.map)
    raceline_dir = os.path.join(map_dir, 'raceline')
    raceline = os.path.join(raceline_dir, 'raceline.csv')
    line = read_line(raceline)
    base = BaseLine(np.column_stack([line['x_m'], line['y_m']]))
    free, resolution, origin = load_free(map_dir, a.map)
    field = DistanceField(free, resolution, origin)
    with open(os.path.join(raceline_dir, 'speed_profile.yaml')) as handle:
        settings = yaml.safe_load(handle)
    team = team_speed_profile(workspace)

    offsets, lower, upper, limits, targets = make_lanes(
        base, field, load_center(raceline_dir), a.count, a.clearance, a.slope, a.kappa_max, a.weight)
    left, right = wall_offsets(base, field)
    out = os.path.join(raceline_dir, 'lanes')
    os.makedirs(out, exist_ok=True)
    write_corridor(os.path.join(out, 'corridor.csv'), base,
                   {'lower': lower, 'upper': upper, 'wall_left': left, 'wall_right': right})
    print(f'{a.map}: raceline {base.length:.1f} m, corridor width min {(upper - lower).min():.2f} '
          f'median {np.median(upper - lower):.2f} m')
    for i, d in enumerate(offsets):
        xy = base.points(d)
        ds = steps(xy)
        v, ax, lap = speed(team, settings, xy, left + right)
        table = {'s_m': np.concatenate([[0.0], np.cumsum(ds)[:-1]]), 'x_m': xy[:, 0], 'y_m': xy[:, 1],
                 'psi_rad': heading(xy), 'kappa_radpm': curvature(xy), 'vx_mps': v, 'ax_mps2': ax,
                 'd_left': np.maximum(left - d, 0.0), 'd_right': np.maximum(right + d, 0.0), 'd_m': d}
        write_line(os.path.join(out, f'lane_{i + 1}.csv'), table, extra=['d_m'])
        gap = '' if i == 0 else (f', gap to lane {i}: min {(offsets[i - 1] - d).min():.2f} '
                                 f'median {np.median(offsets[i - 1] - d):.2f} m')
        raised = f' (limit raised to {limits[i]:.2f})' if limits[i] > max(
            a.kappa_max, np.abs(curvature(base.xy)).max()) + 1e-6 else ''
        print(f'  lane {i + 1}: {ds.sum():.1f} m, lap {lap:.1f} s, max curvature '
              f'{np.abs(table["kappa_radpm"]).max():.2f}{raised}, clearance {field(xy).min():.2f} m, '
              f'more than 5 cm off the parallel line on {100 * np.mean(np.abs(d - targets[i]) > 0.05):.0f} %{gap}')
    meta = {'count': a.count, 'raceline_sha256': digest(raceline),
            'settings': {'clearance': a.clearance, 'kappa_max': a.kappa_max, 'weight': a.weight, 'slope': a.slope},
            'limits': {'a_y': float(settings['a_y']), 'a_acc': float(settings['a_acc']),
                       'a_dec': float(settings['a_dec']), 'kappa_max': float(max(limits))}}
    with open(os.path.join(out, 'lanes.yaml'), 'w') as handle:
        yaml.safe_dump(meta, handle, sort_keys=False)
    plot(os.path.join(out, 'lanes.png'), free, resolution, origin, base, offsets, a.map)
    print(f'wrote {out}')


if __name__ == '__main__':
    main()
