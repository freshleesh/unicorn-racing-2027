"""Every vehicle folder must give a Gazebo model that Gazebo accepts (gen_model.py runs xacro on the source files)."""
import os
import subprocess
import sys

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.normpath(os.path.join(HERE, '..', '..', '..'))
CONFIG = os.path.join(REPO, 'unicorn-mppi', 'config')
VEHICLES = sorted(d for d in os.listdir(CONFIG) if os.path.isfile(os.path.join(CONFIG, d, 'vehicle.yaml')))
GEN_MODEL = os.path.join(HERE, '..', '..', 'unicorn_gz_description', 'scripts', 'gen_model.py')


def generate(vehicle):
    pytest.importorskip('ament_index_python.packages')
    env = dict(os.environ, UNICORN_WS=os.path.dirname(REPO))
    return subprocess.run([sys.executable, GEN_MODEL, '--vehicle', vehicle],
                          capture_output=True, text=True, env=env)


@pytest.mark.parametrize('vehicle', [v for v in VEHICLES if v != 'CAR'])
def test_the_vehicle_gives_a_physical_model(vehicle):
    run = generate(vehicle)
    assert run.returncode == 0, run.stderr[-1500:]


def test_the_unmeasured_car_is_either_physical_or_refused_with_the_reason():
    run = generate('CAR')
    assert run.returncode == 0 or 'triangle inequality' in (run.stderr + run.stdout)
