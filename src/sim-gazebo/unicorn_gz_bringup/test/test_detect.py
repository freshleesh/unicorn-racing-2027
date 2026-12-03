import importlib.util
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'scripts'))
import run_scenario  # noqa: E402

spec = importlib.util.spec_from_file_location('bringup_launch', os.path.join(HERE, '..', 'launch', 'bringup.launch.py'))
bringup = importlib.util.module_from_spec(spec)
spec.loader.exec_module(bringup)


def workspace(tmp_path):
    (tmp_path / 'maps' / 'm' / 'locest').mkdir(parents=True)
    (tmp_path / 'maps' / 'm' / 'locest' / 'curves.npz').write_bytes(b'')
    return str(tmp_path)


def test_detector_only_where_it_can_detect(tmp_path):
    ws = workspace(tmp_path)
    for localization in ('emulator', 'locest'):
        assert bringup._detector(ws, 'm', localization, '0.30', '3') is not None
    assert bringup._detector(ws, 'm', 'none', '0.30', '3') is None
    assert bringup._detector(ws, 'no_curves', 'emulator', '0.30', '3') is None


def test_detector_log_keeps_only_the_obstacle_node_lines(tmp_path):
    out = str(tmp_path / 'run')
    with open(out + '.sim.log', 'w') as handle:
        handle.write('[sim_obstacles.py-16] ready\n[obstacle_node-17] [INFO] [obstacles]: map m\n[gazebo-1] x\n')
    assert run_scenario.detector_log(out) == 1
    with open(out + '.detect.log') as handle:
        assert handle.read() == '[obstacle_node-17] [INFO] [obstacles]: map m\n'
