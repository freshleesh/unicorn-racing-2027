"""Proposals and the write path: only identified values, comments and meta kept."""
import os
import shutil

import pytest
from unicorn_identification import proposal
from unicorn_vehicle_params import cli
import yaml

REPO = os.path.normpath(os.path.join(os.path.dirname(__file__), '..', '..', '..', '..'))
CONFIG = os.path.join(REPO, 'src', 'unicorn-mppi', 'config')
VESC = os.path.join(REPO, 'src', 'unicorn_bringup', 'config', 'vesc.yaml')


def results():
    def fit(values, identified):
        return {'values': values, 'identified': identified, 'ci': {}, 'notes': {},
                'rmse': 0.0123}
    return {
        'servo': fit({'delay': 0.035123456, 'tau': 0.0301, 'rate': 3.2, 'gain': 0.95,
                      'offset': 0.02},
                     {'delay': True, 'tau': True, 'rate': False, 'gain': True,
                      'offset': True}),
        'speed': fit({'tau_accel': 0.31, 'tau_decel': 0.099, 'accel_limit': 5.02,
                      'decel_limit': 9.51},
                     {'tau_accel': True, 'tau_decel': True, 'accel_limit': True,
                      'decel_limit': False}),
        'resistance': fit({'rolling_accel': 0.26, 'drag': 0.0},
                          {'rolling_accel': True, 'drag': False}),
        'kx': fit({'kx': 15.0}, {'kx': False}),
        'tyres': {
            'front': fit({'B': 6.9, 'C': 1.55, 'D': 0.951, 'E': -1.01},
                         {'B': True, 'C': True, 'D': True, 'E': True}),
            'rear': fit({'B': 6.3, 'C': 1.5, 'D': 1.049, 'E': 0.0},
                        {'B': True, 'C': False, 'D': True, 'E': False})},
        'info': {'fit_mode': 'full', 'bags': ['/data/run1', '/data/run2'],
                 'date': '2027-01-05'},
    }


@pytest.fixture(autouse=True)
def workspace(monkeypatch):
    monkeypatch.setenv('UNICORN_WS', REPO)


@pytest.fixture
def folder(tmp_path):
    out = str(tmp_path / 'COPY')
    shutil.copytree(os.path.join(CONFIG, 'SIM'), out)
    return out


@pytest.fixture
def vesc(tmp_path):
    out = str(tmp_path / 'vesc.yaml')
    shutil.copyfile(VESC, out)
    return out


def load(folder, name):
    with open(os.path.join(folder, name)) as handle:
        return yaml.safe_load(handle)


def lines(folder, name):
    return open(os.path.join(folder, name)).read().splitlines()


DRIVER = {'gain': -1.0, 'offset': 0.463}


def test_identified_values_are_written_and_the_others_stay(folder):
    before = load(folder, 'actuators.yaml')
    proposal.apply(folder, 'default', results())
    after = load(folder, 'actuators.yaml')
    assert after['steering']['delay'] == 0.035123
    assert after['steering']['tau'] == 0.0301
    assert after['steering']['rate_max'] == before['steering']['rate_max']
    assert after['speed']['tau_accel'] == 0.31 and after['speed']['accel_limit'] == 5.02
    assert after['speed']['decel_limit'] == before['speed']['decel_limit']
    assert after['resistance']['rolling_accel'] == 0.26
    tire = load(folder, 'tires/default.yaml')['tire']
    assert tire['front'] == {'B': 6.9, 'C': 1.55, 'D': 0.951, 'E': -1.01}
    assert tire['rear']['B'] == 6.3 and tire['rear']['D'] == 1.049
    assert tire['rear']['C'] == 1.5 and tire['kx'] == 15.0


def test_the_fitted_steering_mapping_becomes_the_link(folder):
    proposal.apply(folder, 'default', results())
    steering = load(folder, 'actuators.yaml')['steering']
    assert steering['link_scale'] == 0.95 and steering['link_offset'] == 0.02


def test_vesc_yaml_is_only_written_when_asked_and_then_the_link_goes_back_to_identity(folder, vesc):
    before = lines(os.path.dirname(vesc), 'vesc.yaml')
    proposal.apply(folder, 'default', results())
    assert lines(os.path.dirname(vesc), 'vesc.yaml') == before
    proposal.apply(folder, 'default', results(), vesc_file=vesc, driver=DRIVER)
    steering = load(folder, 'actuators.yaml')['steering']
    assert steering['link_scale'] == 1.0 and steering['link_offset'] == 0.0
    p = load(os.path.dirname(vesc), 'vesc.yaml')['/**']['ros__parameters']
    gain, offset = p['steering_angle_to_servo_gain'], p['steering_angle_to_servo_offset']
    assert gain == pytest.approx(-1.0 / 0.95, rel=1e-4)
    assert offset == pytest.approx(0.463 - (-1.0) * 0.02 / 0.95, rel=1e-4)
    for command in (-0.3, 0.0, 0.25):
        servo = gain * command + offset
        wheel = 0.95 * ((servo - DRIVER['offset']) / DRIVER['gain']) + 0.02
        assert wheel == pytest.approx(command, abs=1e-3)


def test_comments_and_layout_survive_and_meta_says_what_happened(folder):
    before = {n: lines(folder, n) for n in ('actuators.yaml', 'tires/default.yaml')}
    proposal.apply(folder, 'default', results())
    for name, old in before.items():
        new = lines(folder, name)
        assert len(new) == len(old), name
        assert [ln for ln in new if ln.lstrip().startswith('#')] \
            == [ln for ln in old if ln.lstrip().startswith('#')], name
    for name in ('actuators.yaml', 'tires/default.yaml'):
        meta = load(folder, name)['meta']
        assert meta['status'] == 'fitted' and meta['measured_on'] == '2027-01-05'
        assert 'run1' in meta['source'] and 'run2' in meta['source']
        assert meta['fit_error'] == pytest.approx(0.0123)
    assert 'steering.rate_max' in load(folder, 'actuators.yaml')['meta']['source']
    assert 'rear.C' in load(folder, 'tires/default.yaml')['meta']['source']


def test_the_folder_still_checks_after_writing(folder, tmp_path, monkeypatch):
    ws = tmp_path / 'ws'
    shutil.copytree(CONFIG, ws / 'src' / 'unicorn-mppi' / 'config')
    os.symlink(os.path.join(REPO, 'src', 'unicorn_bringup'), ws / 'src' / 'unicorn_bringup')
    monkeypatch.setenv('UNICORN_WS', str(ws))
    proposal.apply(str(ws / 'src' / 'unicorn-mppi' / 'config' / 'SIM'), 'default', results())
    assert cli.check_vehicle('SIM') == []


def test_a_file_with_nothing_identified_is_not_touched(folder):
    r = results()
    for axle in r['tyres'].values():
        axle['identified'] = dict.fromkeys(axle['identified'], False)
    tire = lines(folder, 'tires/default.yaml')
    proposal.apply(folder, 'default', r)
    assert lines(folder, 'tires/default.yaml') == tire


def test_no_steering_mapping_when_it_is_not_identified(folder):
    r = results()
    for key in ('gain', 'offset'):
        r['servo']['identified'][key] = False
    before = load(folder, 'actuators.yaml')['steering']
    proposal.apply(folder, 'default', r)
    after = load(folder, 'actuators.yaml')['steering']
    assert (after['link_scale'], after['link_offset']) == (before['link_scale'], before['link_offset'])
    assert proposal.vesc_calibration(r, DRIVER) is None


def test_proposed_files_are_copies_and_the_source_is_untouched(folder, tmp_path):
    before = lines(folder, 'actuators.yaml')
    target = proposal.propose(folder, 'default', results(), DRIVER, str(tmp_path / 'out'))
    assert lines(folder, 'actuators.yaml') == before
    assert load(target, 'actuators.yaml')['steering']['delay'] == 0.035123
    assert load(target, 'vesc_proposal.yaml')['steering_angle_to_servo_gain'] == pytest.approx(-1.0526, abs=1e-4)


def test_perturbing_the_vehicle_keeps_the_wheelbase(folder, tmp_path):
    path = proposal.perturbed_vehicle(
        folder, 'mass=1.1,inertia=0.9,cg_front=1.1', str(tmp_path / 'v.yaml'))
    old, new = load(folder, 'vehicle.yaml'), yaml.safe_load(open(path))
    assert new['mass'] == pytest.approx(1.1 * old['mass'])
    assert new['yaw_inertia'] == pytest.approx(0.9 * old['yaw_inertia'])
    assert new['cg_to_front'] == pytest.approx(1.1 * old['cg_to_front'])
    assert new['cg_to_front'] + new['cg_to_rear'] == pytest.approx(
        old['cg_to_front'] + old['cg_to_rear'])
    with pytest.raises(ValueError):
        proposal.perturbed_vehicle(folder, 'colour=1.1', str(tmp_path / 'w.yaml'))


def test_a_perturbed_workspace_loads_with_the_one_loader(tmp_path, monkeypatch):
    from unicorn_vehicle_params import files
    ws = proposal.perturbed_workspace('SIM', 'mass=1.1,cg_front=1.1', str(tmp_path / 'ws'))
    monkeypatch.setenv('UNICORN_WS', ws)
    car = files.load_vehicle('SIM')
    assert car.vehicle['mass'] == pytest.approx(1.1 * 3.47)
    assert car.lf + car.lr == pytest.approx(0.33)
