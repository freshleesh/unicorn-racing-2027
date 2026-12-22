import numpy as np
import pytest
from synthetic import lanes
from test_state_machine import drive

from unicorn_lane_changer.state_machine import LaneStateMachine

LIMITS = {'a_y': 3.0, 'a_acc': 2.0, 'a_dec': 2.5}


@pytest.fixture
def machine():
    m = LaneStateMachine(lanes())
    m.update(1.0, 0.0)
    return m


def test_speeds_of_all_lines_and_the_limits_are_replaced(machine):
    new, kappa_max = 0.8 * machine.lanes.v, machine.lanes.limits['kappa_max']
    old, here = machine.reference.v.copy(), int(np.argmin(machine.lanes.base.ahead(1.0)))
    machine.offer_speeds(new, LIMITS)
    machine.update(1.0, 0.0)
    assert machine.lanes.limits == {**LIMITS, 'kappa_max': kappa_max}
    assert machine.reference.v[here] == pytest.approx(old[here], abs=0.1)      # no step at the car
    drive(machine, 0.6 * machine.lanes.base.length)
    np.testing.assert_allclose(machine.reference.v, new[0])
    assert machine.request(1)[0]
    drive(machine, 9.0)
    np.testing.assert_allclose(machine.reference.v, new[1])


def test_new_speeds_wait_for_the_end_of_a_lane_change(machine):
    old = machine.lanes.v
    assert machine.request(1)[0]
    way = machine.reference
    machine.offer_speeds(0.8 * old, LIMITS)
    drive(machine, 1.0)
    assert machine.reference is way and machine.lanes.v is old
    drive(machine, 9.0 + machine.lanes.base.length)
    np.testing.assert_allclose(machine.reference.v, 0.8 * old[1])
