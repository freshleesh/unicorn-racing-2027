import importlib.util
import os
import xml.etree.ElementTree as ET

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
SIM = os.path.dirname(os.path.dirname(HERE))
NS = '{https://cdds.io/config}'

spec = importlib.util.spec_from_file_location('bringup_launch', os.path.join(HERE, '..', 'launch', 'bringup.launch.py'))
bringup = importlib.util.module_from_spec(spec)
spec.loader.exec_module(bringup)


def settings(element):
    return (element.tag.replace(NS, ''), sorted(element.attrib.items()), (element.text or '').strip(),
            [settings(child) for child in element])


def domain(name, key):
    root = ET.parse(os.path.join(SIM, name)).getroot()
    return next(d for d in root.findall(f'{NS}Domain') if d.get('id') == key)


def test_domain_67_of_the_bridge_config_matches_the_simulator_config():
    assert settings(domain('cyclonedds_sim_remote.xml', '67'))[3] == settings(domain('cyclonedds_sim.xml', 'any'))[3]


def test_remote_view_is_refused_outside_the_simulator_domain(monkeypatch):
    for value in ('14', '15', '66'):
        monkeypatch.setenv('ROS_DOMAIN_ID', value)
        with pytest.raises(RuntimeError, match='remote_view'):
            bringup._remote_view('/nonexistent')
    monkeypatch.setenv('ROS_DOMAIN_ID', '67')
    assert bringup._remote_view('/nonexistent') is not None
