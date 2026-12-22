import os

import numpy as np
import pytest

import conftest
from unicorn_speed_fit.apply import CHANGE_ACCEL, blend
from unicorn_speed_fit.profiles import MapProfiles

RACELINE = os.path.join(conftest.WORKSPACE, 'maps', 'map_1127_1959', 'raceline')


@pytest.fixture(scope='module')
def profiles():
    return MapProfiles(RACELINE, conftest.WORKSPACE)


def test_limits_of_the_map_give_the_speeds_of_the_files(profiles):
    assert len(profiles.lines) == 6 and max(profiles.file_error()) < 0.01


def test_every_line_keeps_the_given_limits(profiles):
    limits = {'a_y': 3.4, 'a_acc': 2.6, 'a_dec': 3.1}
    for v, line in zip(profiles.speeds(limits), profiles.lines):
        ax = (np.roll(v, -1) ** 2 - v ** 2) / (2.0 * line.ds)
        assert (v ** 2 * np.abs(line.kappa)).max() <= 3.4 + 1e-6
        assert ax.max() <= 2.6 + 1e-6 and ax.min() >= -3.1 - 1e-6


def test_new_speeds_start_ahead_of_the_car():
    old, new, ahead = np.full(100, 5.0), np.full(100, 3.0), np.arange(100) * 0.1
    v = blend(old, new, ahead)
    assert v[0] == 5.0 and v[-1] == 3.0
    assert np.all((v[:-1] ** 2 - v[1:] ** 2) / 0.2 <= CHANGE_ACCEL + 1e-9)
    assert blend(new, old, ahead)[0] == 3.0
