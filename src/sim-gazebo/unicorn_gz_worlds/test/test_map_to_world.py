import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'scripts'))
import map_to_world  # noqa: E402


def square(lo, hi, n=400):
    t = np.linspace(0.0, 1.0, n, endpoint=False)
    edge = np.concatenate([np.stack([lo + (hi - lo) * t, np.full(n, lo)], 1),
                           np.stack([np.full(n, hi), lo + (hi - lo) * t], 1),
                           np.stack([hi - (hi - lo) * t, np.full(n, hi)], 1),
                           np.stack([np.full(n, lo), hi - (hi - lo) * t], 1)])
    return edge


def cell(occ, res, origin, x, y):
    return occ[int((y - origin[1]) / res), int((x - origin[0]) / res)]


def test_curves_world_has_walls_outside_the_outer_and_inside_the_inner_curve(tmp_path):
    path = tmp_path / 'curves.npz'
    np.savez(path, c0=square(5.0, 15.0), c1=square(8.0, 12.0))
    occ, res, origin = map_to_world.occupancy_from_curves(str(path))
    assert cell(occ, res, origin, 6.5, 6.5) == 0
    assert cell(occ, res, origin, 4.9, 10.0) == 100
    assert cell(occ, res, origin, 15.1, 10.0) == 100
    assert cell(occ, res, origin, 8.1, 10.0) == 100
    assert cell(occ, res, origin, 7.9, 10.0) == 0


def test_curves_world_extent_covers_curves_far_from_the_origin(tmp_path):
    path = tmp_path / 'curves.npz'
    np.savez(path, c0=square(-40.0, -20.0), c1=square(-35.0, -25.0))
    occ, res, origin = map_to_world.occupancy_from_curves(str(path))
    assert origin[0] < -40.0 and origin[1] < -40.0
    assert origin[0] + occ.shape[1] * res > -20.0 + 0.15
    assert origin[1] + occ.shape[0] * res > -20.0 + 0.15
    assert cell(occ, res, origin, -40.1, -30.0) == 100
    assert cell(occ, res, origin, -19.9, -30.0) == 100
    assert cell(occ, res, origin, -20.1, -30.0) == 0
