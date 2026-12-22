import numpy as np
import pytest
from synthetic import lanes

from unicorn_lane_changer.local_path import BEHIND, path_columns, stations_ahead
from unicorn_lane_changer.transition import Reference


def test_the_path_starts_behind_the_car_and_runs_over_the_seam():
    base = lanes(0.8, 4.0).base
    for s in (0.1, 5.0, base.length - 0.2):
        i = stations_ahead(base, s, 6.0)
        gaps = np.hypot(*np.diff(base.xy[i], axis=0).T)
        assert gaps.max() < 1.5 * base.length / base.n
        assert gaps.sum() == pytest.approx(6.0 + BEHIND, abs=0.3)
        assert (s - base.s[i[0]]) % base.length == pytest.approx(BEHIND, abs=0.15)


def test_the_path_never_meets_itself():
    base = lanes(0.8, 4.0).base
    assert len(stations_ahead(base, 3.0, 1000.0)) <= 0.9 * base.n + 1


def test_columns_of_a_lane():
    tracks = lanes(0.8, 4.0)
    c = path_columns(tracks, Reference(tracks.d[1], tracks.v[1]))
    xy = np.column_stack([c['x_m'], c['y_m']])
    assert np.allclose(np.hypot(*(xy - tracks.base.xy).T), np.abs(c['d_m']))
    assert np.allclose(c['d_left'] + c['d_right'], tracks.wall_left + tracks.wall_right)
    assert all(np.isfinite(v).all() and len(v) == tracks.base.n for v in c.values())


def test_the_stop_stays_in_the_path():
    tracks = lanes(0.8, 4.0)
    v = tracks.v[0].copy()
    v[40:60] = 0.0
    c = path_columns(tracks, Reference(tracks.d[0], v))
    assert (c['vx_mps'][40:60] == 0.0).all()
