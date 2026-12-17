"""ROSDog 实机 bringup 预留包的契约检查（配置可加载、launch --show-args 可读）。"""
import os
import subprocess
from pathlib import Path

import yaml

PKG = Path(__file__).resolve().parents[1]
REPO_ROOT = PKG.parents[1]


def _env():
    env = dict(os.environ)
    env.setdefault('ROS_DOMAIN_ID', '87')
    return env


def test_launch_file_show_args_lists_reserved_arguments():
    proc = subprocess.run(
        ['ros2', 'launch', 'ros2_demo_rosdog_bringup', 'robot.launch.py', '--show-args'],
        capture_output=True, text=True, env=_env(), timeout=60)
    assert proc.returncode == 0, proc.stdout + proc.stderr
    for argument in ('robot_profile', 'use_sim_time', 'vendor_launch', 'urdf_file'):
        assert f"'{argument}'" in proc.stdout, proc.stdout
    assert "default: 'false'" in proc.stdout


def test_slam_params_are_adapted_to_coin_d6_range():
    params = yaml.safe_load((PKG / 'config' / 'slam_params_rosdog.yaml').read_text(encoding='utf-8'))
    node = params['slam_toolbox']['ros__parameters']
    assert node['max_laser_range'] == 12.0
    assert node['min_laser_range'] == 0.05
    assert node['resolution'] == 0.05
    assert node['scan_topic'] == '/scan'


def test_dock_is_reserved_at_origin_and_maps_dir_exists():
    dock = yaml.safe_load((PKG / 'config' / 'dock.yaml').read_text(encoding='utf-8'))
    assert dock == {'x': 0.0, 'y': 0.0, 'yaw': 0.0}
    assert (PKG / 'maps').is_dir()


def test_patrol_template_documents_config_fields():
    text = (PKG / 'config' / 'patrol_rosdog.yaml.template').read_text(encoding='utf-8')
    assert 'robot_profile:' in text
    assert 'charging:' in text and 'mode: manual' in text
