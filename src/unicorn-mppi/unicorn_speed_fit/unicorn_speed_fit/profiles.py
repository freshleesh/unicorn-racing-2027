"""Speed profiles of a map's raceline and lanes for given acceleration limits. No ROS.

The calculation is that of tools/raceline/speed_profile.py with the settings the map was made with
(speed_profile.yaml); only a_y, a_acc and a_dec are replaced.
"""
import csv
import hashlib
import importlib.util
import os

import numpy as np
import yaml

LIMITS = ('a_y', 'a_acc', 'a_dec')


def digest(path):
    with open(path, 'rb') as handle:
        return hashlib.sha256(handle.read()).hexdigest()


def _team_profile(workspace):
    path = os.path.join(workspace, 'tools', 'raceline', 'speed_profile.py')
    spec = importlib.util.spec_from_file_location('team_speed_profile', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class _Line:
    def __init__(self, path, settings, team):
        with open(path) as handle:
            rows = list(csv.DictReader(handle))
        at = lambda key: np.array([float(r[key]) for r in rows])  # noqa: E731
        xy = np.column_stack([at('x_m'), at('y_m')])
        self.file_speed, self.kappa = at('vx_mps'), at('kappa_radpm')
        self.ds = np.maximum(np.hypot(*(np.roll(xy, -1, axis=0) - xy).T), 1e-3)
        s, length = np.concatenate([[0.0], np.cumsum(self.ds)[:-1]]), self.ds.sum()
        narrow = at('d_left') + at('d_right') < settings['narrow_width']
        if narrow.any():
            gap = np.abs(s[:, None] - s[narrow][None, :])
            narrow = np.minimum(gap, length - gap).min(axis=1) <= settings['narrow_pad']
        self.narrow, self.steer = narrow, None
        if settings.get('steer_margin', 0.0) > 0.0:
            self.steer = team.steer_cap(
                self.kappa, 0.33, settings['understeer_d'], settings['a_max'], settings['c_right'],
                settings['steer_left'], settings['steer_right'], settings['steer_margin'])


class MapProfiles:
    """Line 0 is the raceline, 1..N the lanes."""

    def __init__(self, raceline_dir, workspace):
        with open(os.path.join(raceline_dir, 'speed_profile.yaml')) as handle:
            self.settings = yaml.safe_load(handle)
        self.team = _team_profile(workspace)
        raceline = os.path.join(raceline_dir, 'raceline.csv')
        self.sha256 = digest(raceline)
        paths, meta = [raceline], os.path.join(raceline_dir, 'lanes', 'lanes.yaml')
        if os.path.exists(meta):
            with open(meta) as handle:
                lanes = yaml.safe_load(handle)
            if lanes['raceline_sha256'] != self.sha256:
                raise RuntimeError(f'{raceline} changed after the lanes were made: run make_lanes again')
            paths += [os.path.join(raceline_dir, 'lanes', f'lane_{i + 1}.csv') for i in range(lanes['count'])]
        self.lines = [_Line(p, self.settings, self.team) for p in paths]
        self.limits = {k: float(self.settings[k]) for k in LIMITS}

    def speeds(self, limits):
        q = self.settings
        return [self.team.profile(
            line.kappa, line.ds, np.zeros(len(line.ds)), limits['a_y'], limits['a_acc'], limits['a_dec'], q['v_max'],
            q['err_per_mps'], q['v_proven'], narrow=line.narrow, v_narrow=q['v_narrow'],
            tight_kappa=q.get('tight_kappa', 0.0), v_tight=q.get('v_tight', 0.0), v_steer=line.steer)[0]
            for line in self.lines]

    def file_error(self):
        """[m/s] how far the speeds of the map's settings are (below, above) those in the files at most."""
        gaps = [v - line.file_speed for v, line in zip(self.speeds(self.limits), self.lines)]
        return max(float(-g.min()) for g in gaps), max(float(g.max()) for g in gaps)
