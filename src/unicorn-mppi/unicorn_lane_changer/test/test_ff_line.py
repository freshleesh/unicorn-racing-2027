import math

import numpy as np
import pytest
from synthetic import stadium

pytest.importorskip('unicorn_control')
from unicorn_control.ff_core import FFController  # noqa: E402
from unicorn_lane_changer.ff_lane_node import ReferenceRaceline  # noqa: E402


def test_team_controller_drives_a_reference_and_survives_a_swap():
    xy = stadium()
    line = ReferenceRaceline(xy[:, 0], xy[:, 1], np.full(len(xy), 2.0))
    assert abs(line.at(line.s[len(xy) // 2 - 20], line.kappa) - 0.4) < 0.02
    control = FFController(line, speed_scale=1.0)
    x, y, yaw, v = 1.0, 0.0, 0.0, 1.0
    errors = []
    for k in range(1500):
        if k == 400:
            control.line, control.hint = ReferenceRaceline(xy[:, 0], xy[:, 1] + 0.2, np.full(len(xy), 2.0)), None
        out = control.step(x, y, yaw, v, 0.02)
        v = out['v_cmd']
        x, y = x + v * math.cos(yaw) * 0.02, y + v * math.sin(yaw) * 0.02
        yaw += v * math.tan(out['delta']) / 0.33 * 0.02
        errors.append(abs(out['e']))
    assert max(errors[300:400]) < 0.05 and max(errors[600:]) < 0.05


def test_bad_reference_is_rejected():
    with pytest.raises(ValueError):
        ReferenceRaceline([0.0, 1.0, float('nan'), 0.0], [0.0, 0.0, 1.0, 1.0], [1.0] * 4)
