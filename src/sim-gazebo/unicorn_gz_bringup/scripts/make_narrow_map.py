#!/usr/bin/env python3
"""Make <map>_narrow: the same map whose raceline.csv bounds are `--shrink` m closer on each side.

Gazebo's walls stay where they are; only MPPI's bounds tighten, as when raceline.csv is narrower than the real track.
Everything else is linked to the original.
"""
import argparse
import os
import shutil

import numpy as np

import sim_common


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--map', default='map_1127_1959')
    ap.add_argument('--shrink', type=float, default=0.15)
    ap.add_argument('--floor', type=float, default=0.15, help='smallest remaining bound per side [m]')
    args = ap.parse_args()
    src, dst = sim_common.map_dir(args.map), sim_common.map_dir(args.map + '_narrow')
    if os.path.exists(dst):
        shutil.rmtree(dst)
    os.makedirs(os.path.join(dst, 'raceline'))
    for name in os.listdir(src):
        if name in ('raceline', 'grid'):
            continue
        os.symlink(os.path.join(src, name), os.path.join(dst, name))
    os.makedirs(os.path.join(dst, 'grid'))
    for name in os.listdir(os.path.join(src, 'grid')):
        os.symlink(os.path.join(src, 'grid', name), os.path.join(dst, 'grid', name))
        if name.startswith(args.map):    # the world generator looks for grid/<map>.yaml
            os.symlink(os.path.join(src, 'grid', name),
                       os.path.join(dst, 'grid', args.map + '_narrow' + name[len(args.map):]))
    for name in os.listdir(os.path.join(src, 'raceline')):
        if name != 'raceline.csv':
            os.symlink(os.path.join(src, 'raceline', name), os.path.join(dst, 'raceline', name))
    with open(os.path.join(src, 'raceline', 'raceline.csv')) as handle:
        header = handle.readline()
    table = np.genfromtxt(os.path.join(src, 'raceline', 'raceline.csv'), delimiter=',', names=True)
    names = table.dtype.names
    for key in ('d_left', 'd_right'):
        table[key] = np.maximum(table[key] - args.shrink, args.floor)
    np.savetxt(os.path.join(dst, 'raceline', 'raceline.csv'), np.column_stack([table[n] for n in names]),
               delimiter=',', header=header.strip(), comments='', fmt='%.6f')
    print(dst)


if __name__ == '__main__':
    main()
