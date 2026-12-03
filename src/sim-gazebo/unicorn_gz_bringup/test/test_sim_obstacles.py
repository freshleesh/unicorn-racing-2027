import math
import os
import sys
import xml.etree.ElementTree as ET

import numpy as np
import yaml

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'scripts'))
import sim_obstacles  # noqa: E402

LINE = {'s': np.array([0.0, 1.0, 2.0]), 'psi': np.array([0.0, math.pi / 2, math.pi]),
        'xy': np.array([[0.0, 0.0], [1.0, 0.0], [1.0, 1.0]])}


def write(tmp_path, entries):
    path = tmp_path / 'obstacles.yaml'
    path.write_text(yaml.safe_dump({'obstacles': entries}))
    return str(path)


def test_load_items_cylinder_box_and_offset_to_the_left(tmp_path):
    items = sim_obstacles.load_items(write(tmp_path, [
        {'s': 1.0, 'd': 0.2, 'diameter': 0.4},
        {'x': 3.0, 'y': -1.0, 'size': [0.3, 0.2, 0.3], 'yaw': 0.5},
        {'x': 0.0, 'y': 1.0, 'diameter': 0.3, 'height': 0.7}]), LINE, 0.5)
    assert items[0]['kind'] == 'cylinder' and items[0]['diameter'] == 0.4 and items[0]['height'] == 0.5
    assert math.isclose(items[0]['x'], 0.8, abs_tol=1e-9) and math.isclose(items[0]['y'], 0.0, abs_tol=1e-9)
    assert items[1] == {'kind': 'box', 'x': 3.0, 'y': -1.0, 'yaw': 0.5, 'size': [0.3, 0.2, 0.3]}
    assert items[2]['height'] == 0.7


def test_old_example_file_still_loads():
    path = os.path.join(os.path.dirname(__file__), '..', 'config', 'obstacles_example.yaml')
    item = sim_obstacles.load_items(path, LINE, 0.5)[0]
    assert item['kind'] == 'box'


def test_model_sdf_is_a_static_model_with_the_given_size():
    cylinder = ET.fromstring(sim_obstacles.model_sdf(
        'o', {'kind': 'cylinder', 'x': 1.0, 'y': 2.0, 'yaw': 0.0, 'diameter': 0.3, 'height': 0.5}))
    assert cylinder.find('model/static').text == 'true'
    assert float(cylinder.find('.//cylinder/radius').text) == 0.15
    assert cylinder.find('model/pose').text.split()[2] == '0.2500'
    box = ET.fromstring(sim_obstacles.model_sdf(
        'o', {'kind': 'box', 'x': 0.0, 'y': 0.0, 'yaw': 0.0, 'size': [0.3, 0.2, 0.4]}))
    assert box.find('.//box/size').text == '0.3 0.2 0.4'
