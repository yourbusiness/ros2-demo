"""RobotProfile / SiteConfig 加载与校验测试（不需要 ROS 节点和 Gazebo）。"""
from pathlib import Path

import pytest

from ros2_demo_robot_profile.robot_profile import (
    ProfileConfigError,
    load_robot_profile,
    resolve_robot_profile,
)
from ros2_demo_robot_profile.site_config import (
    SiteConfigError,
    default_site_path,
    load_site_and_profile,
    load_site_config,
    resolve_path,
    resolve_site_ref,
)

REPO_ROOT = Path(__file__).resolve().parents[3]
ROSDG_PROFILE = REPO_ROOT / 'src' / 'ros2_demo_rosdog_bringup' / 'config' / 'robot.yaml'
ROSDG_SITE = REPO_ROOT / 'src' / 'ros2_demo_rosdog_bringup' / 'config' / 'site.yaml'


def test_go2_sim_profile_keeps_the_existing_sim_baseline():
    profile = resolve_robot_profile('go2_sim')

    assert profile.mode == 'sim' and profile.use_sim_time is True
    assert profile.frames.base == 'base_footprint'
    assert profile.topics.scan == '/scan'
    assert profile.sensors.require_clock is True
    assert profile.sensors.scan_expected_points == 360
    assert profile.sensors.joints_expected_count == 12
    assert profile.sensors.camera_encoding == 'rgb8'
    assert profile.lidar.range_min == 0.15 and profile.lidar.range_max == 25.0
    assert profile.motion.robot_radius == 0.35
    assert profile.charging_mode == 'simulated'
    assert len(profile.nav2.lifecycle_nodes) == 12


def test_rosdog_profile_reserves_real_robot_parameters():
    profile = load_robot_profile(ROSDG_PROFILE)

    assert profile.name == 'rosdog'
    assert profile.mode == 'real' and profile.use_sim_time is False
    assert profile.sensors.require_clock is False
    assert profile.sensors.scan_expected_points is None
    assert profile.sensors.joints_expected_count is None
    assert profile.sensors.camera_encoding == ''
    assert profile.lidar.range_min == 0.05 and profile.lidar.range_max == 12.0
    assert profile.motion.robot_radius == 0.25
    assert profile.motion.max_linear_speed_mps == 0.25
    assert profile.motion.max_angular_speed_rps == 0.8
    assert profile.charging_mode == 'manual'
    assert 'route_server' not in profile.nav2.lifecycle_nodes
    assert 'docking_server' not in profile.nav2.lifecycle_nodes


def test_default_site_is_the_go2_sim_factory():
    site_path = default_site_path(REPO_ROOT)
    site, profile = load_site_and_profile(None, REPO_ROOT)

    assert site.name == 'go2_factory_20x15_sim'
    assert site.mode == 'sim' == profile.mode
    assert resolve_path(site.map_yaml, REPO_ROOT).is_file()
    assert resolve_path(site.dock_yaml, REPO_ROOT).is_file()
    assert resolve_path(site.patrol_config, REPO_ROOT).is_file()
    assert resolve_path(site.slam_params_file, REPO_ROOT).is_file()
    assert resolve_path(site.nav2_params_file, REPO_ROOT).is_file()
    assert resolve_path(site.bringup_launch, REPO_ROOT).is_file()
    assert resolve_path(site.runtime_env, REPO_ROOT).is_file()
    resolved = resolve_site_ref('go2_factory_20x15_sim', REPO_ROOT)
    assert resolved.is_file() and load_site_config(resolved) == site
    assert site_path.is_file()


def test_rosdog_site_points_to_reserved_real_configs():
    site, profile = load_site_and_profile(str(ROSDG_SITE), REPO_ROOT)

    assert site.name == 'rosdog_factory_default'
    assert site.mode == 'real' == profile.mode
    assert resolve_path(site.robot_profile, REPO_ROOT) == ROSDG_PROFILE
    assert resolve_path(site.dock_yaml, REPO_ROOT).is_file()
    assert resolve_path(site.slam_params_file, REPO_ROOT).is_file()
    assert resolve_path(site.runtime_env, REPO_ROOT).is_file()
    assert resolve_path(site.bringup_launch, REPO_ROOT).is_file()
    # 实机首轮不启用自动路线（到货验证里程计后按真实地图补）
    assert site.auto_route == '' and site.inner_route == ''


def test_profile_rejects_unknown_fields_and_bad_values(tmp_path):
    base = f"""
name: test_robot
mode: real
frames:
  base: base_link
"""
    valid = tmp_path / 'valid.yaml'
    valid.write_text(base, encoding='utf-8')
    assert load_robot_profile(valid).frames.base == 'base_link'

    cases = [
        (base + 'extra_top: 1\n', '未知字段'),
        (base.replace('mode: real', 'mode: auto'), 'mode'),
        (base.replace('name: test_robot', 'name: ""'), 'name'),
        (base + 'lidar:\n  range_min: 12.0\n  range_max: 0.05\n', 'range_min'),
        (base + 'charging_mode: auto\n', 'charging_mode'),
        (base + 'nav2:\n  lifecycle_nodes: [a, a]\n', '重复'),
    ]
    for index, (text, reason) in enumerate(cases):
        path = tmp_path / f'bad_{index}.yaml'
        path.write_text(text, encoding='utf-8')
        with pytest.raises(ProfileConfigError, match=reason):
            load_robot_profile(path)


def test_site_rejects_unknown_fields_bad_mode_and_profile_mode_mismatch(tmp_path):
    base = (ROSDG_SITE).read_text(encoding='utf-8')
    bad_unknown = tmp_path / 'unknown.yaml'
    bad_unknown.write_text(base + 'extra_key: 1\n', encoding='utf-8')
    with pytest.raises(SiteConfigError, match='未知字段'):
        load_site_config(bad_unknown)

    bad_mode = tmp_path / 'bad_mode.yaml'
    bad_mode.write_text(base.replace('mode: real', 'mode: auto'), encoding='utf-8')
    with pytest.raises(SiteConfigError, match='mode'):
        load_site_config(bad_mode)

    mismatch = tmp_path / 'mismatch.yaml'
    mismatch.write_text(base.replace('mode: real', 'mode: sim'), encoding='utf-8')
    with pytest.raises(SiteConfigError, match='不一致'):
        load_site_and_profile(str(mismatch), REPO_ROOT)


def test_workspace_relative_paths_resolve(tmp_path):
    path = resolve_path('src/foo/map.yaml', tmp_path)
    assert path == tmp_path / 'src' / 'foo' / 'map.yaml'
    absolute = tmp_path / 'abs.yaml'
    assert resolve_path(str(absolute), '/other') == absolute
