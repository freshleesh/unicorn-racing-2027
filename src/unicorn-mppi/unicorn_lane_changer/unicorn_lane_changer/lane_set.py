"""Lane files of a map: maps/<map>/raceline/lanes/{lane_1..N.csv, corridor.csv, lanes.yaml}."""
import csv
import hashlib
import os

import numpy as np
import yaml

from unicorn_lane_changer.geometry import BaseLine, read_line

CORRIDOR = ['s_m', 'lower', 'upper', 'wall_left', 'wall_right']


def digest(path):
    with open(path, 'rb') as handle:
        return hashlib.sha256(handle.read()).hexdigest()


def write_corridor(path, base, columns):
    with open(path, 'w', newline='') as handle:
        w = csv.writer(handle)
        w.writerow(CORRIDOR)
        for i in range(base.n):
            w.writerow([f'{v:.4f}' for v in (base.s[i], *[columns[k][i] for k in CORRIDOR[1:]])])


class LaneSet:
    """Everything the lane changer needs at run time. Line 0 is the global raceline, 1..N the lanes."""

    def __init__(self, base, offsets, speeds, corridor, limits):
        self.base = base
        self.d = np.asarray(offsets, float)
        self.v = np.asarray(speeds, float)
        self.lower, self.upper = corridor['lower'], corridor['upper']
        self.wall_left, self.wall_right = corridor['wall_left'], corridor['wall_right']
        self.limits = limits
        self.count = len(self.d) - 1

    @classmethod
    def load(cls, raceline_dir):
        folder = os.path.join(raceline_dir, 'lanes')
        meta_file = os.path.join(folder, 'lanes.yaml')
        if not os.path.exists(meta_file):
            raise FileNotFoundError(f'{meta_file} is missing: run make_lanes for this map')
        with open(meta_file) as handle:
            meta = yaml.safe_load(handle)
        raceline = os.path.join(raceline_dir, 'raceline.csv')
        if meta['raceline_sha256'] != digest(raceline):
            raise RuntimeError(f'{raceline} changed after the lanes were made: run make_lanes again')
        line = read_line(raceline)
        base = BaseLine(np.column_stack([line['x_m'], line['y_m']]))
        lanes = [read_line(os.path.join(folder, f'lane_{i + 1}.csv')) for i in range(meta['count'])]
        with open(os.path.join(folder, 'corridor.csv')) as handle:
            rows = list(csv.DictReader(handle))
        corridor = {k: np.array([float(r[k]) for r in rows]) for k in CORRIDOR}
        if len(rows) != base.n or any(len(t['d_m']) != base.n for t in lanes):
            raise RuntimeError(f'{folder}: lane files do not match the raceline')
        return cls(base, [np.zeros(base.n)] + [t['d_m'] for t in lanes],
                   [line['vx_mps']] + [t['vx_mps'] for t in lanes], corridor, meta['limits'])

    def nearest(self, s, d, previous=0, hysteresis=0.03):
        """Lane (1..N) closest to offset d at s; `previous` is kept until another is clearly closer."""
        gaps = [abs(d - self.base.at(self.d[i], s)) for i in range(1, self.count + 1)]
        best = int(np.argmin(gaps)) + 1
        if previous and gaps[previous - 1] <= gaps[best - 1] + hysteresis:
            return previous
        return best
