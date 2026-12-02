import os
import shutil

import pytest
import yaml

from unicorn_vehicle_params import cli, files

REPO = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', '..', '..'))


@pytest.fixture(autouse=True)
def workspace(monkeypatch):
    monkeypatch.setenv('UNICORN_WS', REPO)


def test_every_vehicle_folder_is_found_and_consistent():
    assert {'SIM', 'CAR', 'SIM_IDTEST'} <= set(files.vehicle_names())
    for name in files.vehicle_names():
        assert cli.check_vehicle(name) == [], name


def test_limits_and_calibration_come_from_the_team_files():
    car = files.load_vehicle('SIM')
    assert car.wheelbase == 0.33
    assert car.erpm[0] == 4675.0
    assert car.steer_max == car.gate['max_steering_left']
    assert files.mounting('gl5_laser')[0][0] == 0.13


def test_missing_workspace_variable_is_an_explicit_error(monkeypatch):
    monkeypatch.delenv('UNICORN_WS')
    with pytest.raises(RuntimeError, match='UNICORN_WS'):
        files.vehicle_dir('SIM')


def test_a_wheelbase_that_disagrees_with_vesc_yaml_fails(tmp_path, monkeypatch):
    ws = tmp_path
    shutil.copytree(os.path.join(REPO, 'src', 'unicorn-mppi', 'config'), ws / 'src' / 'unicorn-mppi' / 'config')
    shutil.copytree(os.path.join(REPO, 'src', 'unicorn_bringup', 'config'), ws / 'src' / 'unicorn_bringup' / 'config')
    cli.set_value(str(ws / 'src' / 'unicorn-mppi' / 'config' / 'SIM' / 'vehicle.yaml'), 'cg_to_front', 0.2)
    monkeypatch.setenv('UNICORN_WS', str(ws))
    assert any('wheelbase' in p for p in cli.check_vehicle('SIM'))


def test_set_value_changes_only_that_line(tmp_path):
    path = tmp_path / 'tire.yaml'
    path.write_text('meta:\n  status: unmeasured\ntire:\n  front:\n    B: 3.1   # keep me\n    C: 1.5\n')
    cli.set_value(str(path), 'tire.front.B', 4.1)
    text = path.read_text()
    assert 'B: 4.1' in text and '# keep me' in text and 'C: 1.5' in text
    assert yaml.safe_load(text)['tire']['front']['B'] == 4.1
    with pytest.raises(KeyError):
        cli.set_value(str(path), 'tire.front.Z', 1.0)


def test_meta_is_required(tmp_path):
    assert cli.check_meta('x', {'a': 1})
    assert cli.check_meta('x', {'meta': {'status': 'wrong', 'measured_on': None, 'source': '', 'fit_error': None}})
    assert not cli.check_meta('x', {'meta': {'status': 'fitted', 'measured_on': None, 'source': '', 'fit_error': None}})
