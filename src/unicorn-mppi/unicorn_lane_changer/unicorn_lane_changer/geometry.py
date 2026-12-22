"""Closed lines given as offsets d along the normals of one base line (the global raceline)."""
import csv

import numpy as np

COLUMNS = ['s_m', 'x_m', 'y_m', 'psi_rad', 'kappa_radpm', 'vx_mps', 'ax_mps2', 'd_left', 'd_right']


def wrap_angle(a):
    return (a + np.pi) % (2.0 * np.pi) - np.pi


def _derivatives(xy):
    after, before = np.roll(xy, -1, axis=0), np.roll(xy, 1, axis=0)
    return (after - before) / 2.0, after - 2.0 * xy + before


def curvature(xy):
    first, second = _derivatives(xy)
    cross = first[:, 0] * second[:, 1] - first[:, 1] * second[:, 0]
    return cross / np.hypot(*first.T) ** 3


def curvature_jacobian(xy, normal):
    """d(kappa_i)/d(d_j) for xy = base + d * normal; three entries per row."""
    n = len(xy)
    first, second = _derivatives(xy)
    speed = np.hypot(*first.T)
    cross = first[:, 0] * second[:, 1] - first[:, 1] * second[:, 0]
    out = np.zeros((n, n))
    rows = np.arange(n)
    for shift, a, b in ((-1, -0.5, 1.0), (0, 0.0, -2.0), (1, 0.5, 1.0)):
        j = (rows + shift) % n
        d1, d2 = a * normal[j], b * normal[j]
        d_cross = (d1[:, 0] * second[:, 1] + first[:, 0] * d2[:, 1]
                   - d1[:, 1] * second[:, 0] - first[:, 1] * d2[:, 0])
        d_speed = np.sum(first * d1, axis=1) / speed
        out[rows, j] = d_cross / speed ** 3 - 3.0 * cross * d_speed / speed ** 4
    return out


def steps(xy):
    return np.hypot(*(np.roll(xy, -1, axis=0) - xy).T)


def heading(xy):
    first, _ = _derivatives(xy)
    return np.arctan2(first[:, 1], first[:, 0])


class BaseLine:
    """Stations of the global raceline, its normals and Frenet projection onto them."""

    def __init__(self, xy):
        self.xy = np.asarray(xy, float)
        self.n = len(self.xy)
        self.psi = heading(self.xy)
        self.tangent = np.column_stack([np.cos(self.psi), np.sin(self.psi)])
        self.normal = np.column_stack([-self.tangent[:, 1], self.tangent[:, 0]])
        self.ds = steps(self.xy)
        self.s = np.concatenate([[0.0], np.cumsum(self.ds)[:-1]])
        self.length = float(self.ds.sum())

    def points(self, d):
        return self.xy + np.asarray(d)[:, None] * self.normal

    def project(self, x, y, hint=None, window=15, d_min=None, d_max=None):
        """(s, d, index). With `hint` only nearby stations are searched, so the projection cannot jump
        to a parallel part of the track; without it, stations whose corridor holds the point win."""
        rel = np.array([x, y]) - self.xy
        dist = np.hypot(*rel.T)
        if hint is not None:
            candidates = (hint + np.arange(-window, window + 1)) % self.n
        else:
            candidates = np.arange(self.n)
            if d_min is not None:
                d_all = np.sum(rel * self.normal, axis=1)
                inside = (d_all > d_min - 0.2) & (d_all < d_max + 0.2) & (
                    np.abs(np.sum(rel * self.tangent, axis=1)) < 0.3)
                if inside.any():
                    candidates = np.flatnonzero(inside)
        i = int(candidates[np.argmin(dist[candidates])])
        along = float(rel[i] @ self.tangent[i])
        return (self.s[i] + along) % self.length, float(rel[i] @ self.normal[i]), i

    def ahead(self, s_from):
        """Arc length from s_from forward to every station, in [0, length)."""
        return (self.s - s_from) % self.length

    def at(self, values, s):
        return float(np.interp(s % self.length, np.append(self.s, self.length),
                               np.append(values, values[0])))


def read_line(path):
    """Columns of a raceline.csv style file; the repeated last point is dropped."""
    with open(path) as handle:
        rows = list(csv.DictReader(handle))
    table = {k: np.array([float(r[k]) for r in rows]) for k in rows[0]}
    if np.hypot(table['x_m'][0] - table['x_m'][-1], table['y_m'][0] - table['y_m'][-1]) < 1e-3:
        table = {k: v[:-1] for k, v in table.items()}
    return table


def write_line(path, table, extra=()):
    names = COLUMNS + list(extra)
    with open(path, 'w', newline='') as handle:
        w = csv.writer(handle)
        w.writerow(names)
        for i in list(range(len(table['x_m']))) + [0]:
            row = {k: table[k][i] for k in names}
            w.writerow([f'{row[k]:.6f}' for k in names])
