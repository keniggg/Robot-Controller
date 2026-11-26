"""Launch path resolution only; never import/connect the physical SDK."""
from pathlib import Path
import xml.etree.ElementTree as ET

import yaml


PACKAGE = Path(__file__).resolve().parents[1]


def test_tactile_config_does_not_supply_an_unexpanded_roslaunch_expression():
    config = yaml.safe_load((PACKAGE / 'config/tactile.yaml').read_text())
    assert config['tactile']['sdk_path'] == ''
    assert config['tactile']['simulate'] is False
    assert config['tactile']['port'] == '/dev/alicia_skin'


def test_sensor_launch_supplies_workspace_relative_sdk_after_loading_yaml():
    launch = ET.parse(str(PACKAGE / 'launch/sensors.launch')).getroot()
    children = list(launch)
    config = next(n for n in children if n.tag == 'rosparam'
                  and n.attrib.get('file', '').endswith('/config/tactile.yaml'))
    param = next(n for n in children if n.tag == 'param'
                 and n.attrib.get('name') == '/tactile/sdk_path')
    assert children.index(param) > children.index(config)
    assert param.attrib['value'] == '$(dirname)/../../Electronic-Skin-ML'
    assert 'catkin_ws' not in param.attrib['value']


def test_calibration_launch_never_starts_arm_or_a_second_skin_reader():
    launch = ET.parse(str(PACKAGE / 'launch/tactile_calibration.launch')).getroot()
    nodes = [n.attrib.get('type') for n in launch.iter('node')]
    includes = [n.attrib.get('file', '') for n in launch.iter('include')]
    assert nodes == ['tactile_calibration_node.py']
    assert all('bringup.launch' not in p and 'sensors.launch' not in p for p in includes)
