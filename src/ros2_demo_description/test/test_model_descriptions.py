import re
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest
import yaml

PKG = Path(__file__).resolve().parents[1]
CASES = {
    'go2': {
        'joints': [f'{leg}_{joint}_joint' for leg in ('FL', 'FR', 'RL', 'RR')
                   for joint in ('hip', 'thigh', 'calf')],
        'base': 'base',
        'imu': 'imu',
        'stand_positions': [0.0, 0.9, -1.8] * 4,
    },
}


def expand(robot, *args):
    path = PKG / 'robots' / robot / 'robot.urdf.xacro'
    proc = subprocess.run(
        ['xacro', str(path), f'robot_namespace:={robot}', *args],
        capture_output=True,
        text=True,
    )
    assert proc.returncode == 0, proc.stderr
    return ET.fromstring(proc.stdout)


def joints(root):
    return [
        joint.get('name') for joint in root.findall('joint')
        if joint.get('type') in ('revolute', 'continuous', 'prismatic')
    ]


@pytest.mark.parametrize('robot', list(CASES))
def test_model_and_controller_contract(robot, tmp_path):
    case = CASES[robot]
    root = expand(robot)
    assert joints(root) == case['joints']
    assert root.find(f"link[@name='{case['base']}']") is not None
    assert root.find(
        f"gazebo[@reference='{case['imu']}']/sensor[@type='imu']") is not None
    assert not root.findall(".//plugin[@name='gazebo_ros_control']")
    assert root.find('ros2_control') is None
    assert root.find(
        ".//plugin[@name='gz_ros2_control::GazeboSimROS2ControlPlugin']") is None

    controllers = {
        plugin.findtext('joint_name'): plugin
        for plugin in root.findall(
            "gazebo/plugin[@name='gz::sim::systems::JointPositionController']")
    }
    assert list(controllers) == case['joints']
    for name, position in zip(case['joints'], case['stand_positions']):
        plugin = controllers[name]
        assert float(plugin.findtext('initial_position')) == position
        assert plugin.findtext('topic') == f'/{robot}/joints/{name}/cmd_pos'

    state = root.find(
        "gazebo/plugin[@name='gz::sim::systems::JointStatePublisher']")
    assert state is not None
    assert state.findtext('topic') == f'/{robot}/joint_states'
    assert [item.text for item in state.findall('joint_name')] == case['joints']

    for mesh in root.iter('mesh'):
        prefix = 'package://ros2_demo_description/'
        assert mesh.get('filename').startswith(prefix)
        assert (PKG / mesh.get('filename')[len(prefix):]).is_file()

    for inertia in root.iter('inertia'):
        assert all(float(inertia.get(key)) > 0 for key in ('ixx', 'iyy', 'izz'))

    manifest = yaml.safe_load((PKG / 'config' / 'robots.yaml').read_text())
    assert manifest[robot]['joints'] == case['joints']
    assert manifest[robot]['stand_positions'] == case['stand_positions']

    urdf = tmp_path / f'{robot}.urdf'
    urdf.write_text(ET.tostring(root, encoding='unicode'))
    checked = subprocess.run(
        ['check_urdf', str(urdf)], capture_output=True, text=True)
    assert checked.returncode == 0, checked.stdout + checked.stderr


@pytest.mark.parametrize('robot', list(CASES))
def test_source_provenance(robot):
    source = (PKG / 'robots' / robot / 'SOURCE.md').read_text()
    assert re.search(r'\b[0-9a-f]{40}\b', source)
    assert (PKG / 'robots' / robot / 'LICENSE').is_file()
