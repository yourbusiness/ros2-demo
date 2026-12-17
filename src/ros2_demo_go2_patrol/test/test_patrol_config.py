"""Go2 巡检配置解析与校验的单元测试（不需要 ROS / Nav2 / Gazebo）。"""

from pathlib import Path

import pytest

from ros2_demo_go2_mapping.dock_pose import load_dock_pose
from ros2_demo_go2_patrol.patrol_config import (
    CaptureConfig,
    ChargingConfig,
    LowBatteryConfig,
    RetryConfig,
    RobotConfig,
    Waypoint,
    WaypointConfigError,
    load_patrol_config,
)

PKG = Path(__file__).resolve().parents[1]
GO2_CONFIG = PKG / 'config' / 'go2_factory_20x15.yaml'


VALID_YAML = """\
frame_id: map
waypoints:
  - name: a
    x: 1.0
    y: 2.0
    yaw: 0.5
  - name: b
    x: 3.0
    y: 4.0
"""


def write_yaml(tmp_path, text):
    path = tmp_path / 'points.yaml'
    path.write_text(text, encoding='utf-8')
    return path


# ---------------------------------------------------------------------------
# Go2 扩展配置与校验（迁自 ros2_demo_patrol）
# ---------------------------------------------------------------------------

def test_load_go2_config_reads_capture_and_charging():
    config = load_patrol_config(GO2_CONFIG)
    assert config.frame_id == 'map'
    assert len(config.waypoints) == 12
    dock = load_dock_pose()      # 充电点就是出生点，位姿以建图包的 config/dock.yaml 为准
    assert config.charging_point == Waypoint('charger', dock['x'], dock['y'], dock['yaw'])
    assert config.robot.base_frame == 'base_footprint'
    assert config.robot.camera_topic == '/front_camera/image_raw'
    assert config.retry.max_retries == 1
    assert config.capture.exposure_gain_step == 0.5
    assert config.charging.duration_s == 10.0
    assert config.low_battery == LowBatteryConfig(
        after_waypoint='machine_nc_left', battery_percent=15.0, threshold_percent=20.0)
    assert len({w.device for w in config.waypoints}) == 6
    assert all(w.device and w.simulated_light_lux > 0 for w in config.waypoints)


def test_load_minimal_old_style_config_uses_defaults(tmp_path):
    config = load_patrol_config(write_yaml(tmp_path, VALID_YAML))

    assert config.charging_point is None
    assert config.output_dir == 'patrol_results'
    assert config.robot.base_frame == 'base_footprint'
    assert config.robot.camera_frame == 'front_camera'
    assert config.robot.camera_topic == '/front_camera/image_raw'
    assert config.robot.odom_topic == '/odom'
    assert config.charging.mode == 'simulated'
    assert config.retry.max_retries == 1
    assert config.retry.server_wait_timeout_s == 30.0
    assert config.retry.navigation_timeout_s == 120.0
    assert config.capture.exposure_gain_step == 0.5
    assert config.charging.duration_s == 10.0
    assert config.charging.initial_percent == 35.0
    assert config.low_battery is None
    assert config.waypoints[0].device == ''
    assert config.waypoints[0].simulated_light_lux == 300.0


def test_waypoint_name_cannot_escape_output_directory(tmp_path):
    path = write_yaml(tmp_path, """\
waypoints:
  - name: ../escape
    x: 0.0
    y: 0.0
""")
    with pytest.raises(WaypointConfigError, match='只能包含'):
        load_patrol_config(path)


@pytest.mark.parametrize(
    ('section_yaml', 'expected_match'),
    [
        ('capture:\n  settle_timeout: 5.0\n', '未知字段'),
        ('robot:\n  unknown_frame: base_link\n', '未知字段'),
        ('retry:\n  retries: 2\n', '未知字段'),
        ('charging:\n  target_percent: 100.0\n', '未知字段'),
        (
            'charging_point:\n  name: charger\n  x: 0.0\n  y: 0.0\n'
            '  extra: 1\n',
            '未知字段',
        ),
    ],
)
def test_load_config_rejects_unknown_section_key(
        tmp_path, section_yaml, expected_match):
    path = write_yaml(tmp_path, VALID_YAML + section_yaml)
    with pytest.raises(WaypointConfigError, match=expected_match):
        load_patrol_config(path)


@pytest.mark.parametrize(
    ('bad_retry_yaml', 'expected_match'),
    [
        ('retry:\n  max_retries: -1\n', 'max_retries'),
        ('retry:\n  max_retries: true\n', 'max_retries'),
    ],
)
def test_load_config_rejects_invalid_max_retries(
        tmp_path, bad_retry_yaml, expected_match):
    path = write_yaml(tmp_path, VALID_YAML + bad_retry_yaml)
    with pytest.raises(WaypointConfigError, match=expected_match):
        load_patrol_config(path)


@pytest.mark.parametrize(
    ('bad_timeout_yaml', 'expected_match'),
    [
        ('retry:\n  server_wait_timeout_s: 0\n', 'server_wait_timeout_s'),
        ('retry:\n  navigation_timeout_s: -10.0\n', 'navigation_timeout_s'),
        ('capture:\n  settle_timeout_s: 0.0\n', 'settle_timeout_s'),
        ('capture:\n  image_timeout_s: -1.0\n', 'image_timeout_s'),
        ('charging:\n  duration_s: 0.0\n', 'duration_s'),
    ],
)
def test_load_config_rejects_non_positive_timeout(
        tmp_path, bad_timeout_yaml, expected_match):
    path = write_yaml(tmp_path, VALID_YAML + bad_timeout_yaml)
    with pytest.raises(WaypointConfigError, match=expected_match):
        load_patrol_config(path)


@pytest.mark.parametrize(
    'bad_lux_yaml',
    [
        'capture:\n  illumination_min_lux: 500.0\n'
        '  illumination_max_lux: 500.0\n',
        'capture:\n  illumination_min_lux: 600.0\n'
        '  illumination_max_lux: 500.0\n',
        'capture:\n  illumination_min_lux: -1.0\n',
    ],
)
def test_load_config_rejects_invalid_illumination_range(
        tmp_path, bad_lux_yaml):
    path = write_yaml(tmp_path, VALID_YAML + bad_lux_yaml)
    with pytest.raises(WaypointConfigError, match='illumination'):
        load_patrol_config(path)


@pytest.mark.parametrize(
    ('bad_gain_yaml', 'expected_match'),
    [
        (
            'capture:\n  exposure_gain_min: 2.0\n'
            '  exposure_gain_max: 1.0\n',
            'exposure_gain',
        ),
        ('capture:\n  exposure_gain_min: 0.0\n', 'exposure_gain_min'),
        ('capture:\n  exposure_gain_step: 0\n', 'exposure_gain_step'),
    ],
)
def test_load_config_rejects_invalid_exposure_gain(
        tmp_path, bad_gain_yaml, expected_match):
    path = write_yaml(tmp_path, VALID_YAML + bad_gain_yaml)
    with pytest.raises(WaypointConfigError, match=expected_match):
        load_patrol_config(path)


@pytest.mark.parametrize('percent', [-1.0, 120.0])
def test_load_config_rejects_out_of_range_initial_percent(tmp_path, percent):
    path = write_yaml(
        tmp_path, VALID_YAML + f'charging:\n  initial_percent: {percent}\n')
    with pytest.raises(WaypointConfigError, match='initial_percent'):
        load_patrol_config(path)


@pytest.mark.parametrize(
    ('bad_section_yaml', 'expected_match'),
    [
        ('retry: 3\n', 'retry'),
        ('robot: []\n', 'robot'),
        ('capture: bad\n', 'capture'),
        ('charging: true\n', 'charging'),
        ('charging_point: 3\n', 'charging_point'),
    ],
)
def test_load_config_rejects_non_mapping_section(
        tmp_path, bad_section_yaml, expected_match):
    path = write_yaml(tmp_path, VALID_YAML + bad_section_yaml)
    with pytest.raises(WaypointConfigError, match=expected_match):
        load_patrol_config(path)


def test_load_config_rejects_charging_point_duplicate_name(tmp_path):
    path = write_yaml(tmp_path, VALID_YAML + """\
charging_point:
  name: a
  x: 0.0
  y: 0.0
""")
    with pytest.raises(WaypointConfigError, match='重复'):
        load_patrol_config(path)


def test_load_config_rejects_non_positive_simulated_light_lux(tmp_path):
    path = write_yaml(tmp_path, """\
waypoints:
  - name: p1
    x: 0.0
    y: 0.0
    simulated_light_lux: 0
""")
    with pytest.raises(WaypointConfigError, match='simulated_light_lux'):
        load_patrol_config(path)


@pytest.mark.parametrize(
    ('bad_field_yaml', 'expected_match'),
    [
        ('output_dir: ""\n', 'output_dir'),
        ('robot:\n  base_frame: "   "\n', 'base_frame'),
        ('robot:\n  camera_frame: ""\n', 'camera_frame'),
        ('robot:\n  camera_topic: ""\n', 'camera_topic'),
        (
            'capture:\n  stable_linear_speed_mps: -0.01\n',
            'stable_linear_speed_mps',
        ),
        (
            'capture:\n  stable_angular_speed_rps: -0.01\n',
            'stable_angular_speed_rps',
        ),
    ],
)
def test_load_config_rejects_invalid_strings_and_negative_speeds(
        tmp_path, bad_field_yaml, expected_match):
    path = write_yaml(tmp_path, VALID_YAML + bad_field_yaml)
    with pytest.raises(WaypointConfigError, match=expected_match):
        load_patrol_config(path)


def test_load_config_rejects_non_string_device(tmp_path):
    path = write_yaml(tmp_path, """\
waypoints:
  - name: p1
    device: 123
    x: 0.0
    y: 0.0
""")
    with pytest.raises(WaypointConfigError, match='device'):
        load_patrol_config(path)


# ---------------------------------------------------------------------------
# 中途模拟电量不足
# ---------------------------------------------------------------------------

LOW_BATTERY_BASE = VALID_YAML + """\
charging_point:
  name: charger
  x: 0.0
  y: 0.0
charging:
  mode: simulated
"""


def test_load_config_reads_a_valid_low_battery_section(tmp_path):
    path = write_yaml(tmp_path, LOW_BATTERY_BASE + """\
low_battery:
  after_waypoint: a
  battery_percent: 15.0
  threshold_percent: 20.0
""")
    config = load_patrol_config(path)

    assert config.low_battery == LowBatteryConfig(
        after_waypoint='a', battery_percent=15.0, threshold_percent=20.0)


@pytest.mark.parametrize(('low_battery_yaml', 'expected_match'), [
    ('low_battery:\n  after_waypoint: a\n  battery_percent: 15.0\n'
     '  threshold_percent: 20.0\n  extra: 1\n', '未知字段'),
    ('low_battery: 3\n', 'low_battery'),
    ('low_battery:\n  after_waypoint: a\n  battery_percent: 15.0\n', 'threshold_percent'),
    ('low_battery:\n  after_waypoint: ""\n  battery_percent: 15.0\n'
     '  threshold_percent: 20.0\n', 'after_waypoint'),
    ('low_battery:\n  after_waypoint: missing\n  battery_percent: 15.0\n'
     '  threshold_percent: 20.0\n', '不在 waypoints'),
    ('low_battery:\n  after_waypoint: b\n  battery_percent: 15.0\n'
     '  threshold_percent: 20.0\n', '最后一个'),
    ('low_battery:\n  after_waypoint: a\n  battery_percent: 20.0\n'
     '  threshold_percent: 20.0\n', 'battery_percent'),
    ('low_battery:\n  after_waypoint: a\n  battery_percent: 25.0\n'
     '  threshold_percent: 20.0\n', 'battery_percent'),
    ('low_battery:\n  after_waypoint: a\n  battery_percent: -1.0\n'
     '  threshold_percent: 20.0\n', 'battery_percent'),
    ('low_battery:\n  after_waypoint: a\n  battery_percent: 15.0\n'
     '  threshold_percent: 120.0\n', 'threshold_percent'),
])
def test_load_config_rejects_invalid_low_battery_section(
        tmp_path, low_battery_yaml, expected_match):
    path = write_yaml(tmp_path, LOW_BATTERY_BASE + low_battery_yaml)
    with pytest.raises(WaypointConfigError, match=expected_match):
        load_patrol_config(path)


def test_low_battery_requires_a_charging_point_and_simulated_mode(tmp_path):
    low_battery = """\
low_battery:
  after_waypoint: a
  battery_percent: 15.0
  threshold_percent: 20.0
"""
    path = write_yaml(tmp_path, VALID_YAML + low_battery)
    with pytest.raises(WaypointConfigError, match='charging_point'):
        load_patrol_config(path)

    manual = write_yaml(tmp_path, LOW_BATTERY_BASE.replace(
        'mode: simulated', 'mode: manual') + low_battery)
    with pytest.raises(WaypointConfigError, match='simulated'):
        load_patrol_config(manual)


def test_load_config_accepts_valid_boundary_values(tmp_path):
    path = write_yaml(tmp_path, VALID_YAML + """\
retry:
  max_retries: 0
capture:
  stable_linear_speed_mps: 0.0
  stable_angular_speed_rps: 0.0
  illumination_min_lux: 0.0
  illumination_max_lux: 100.0
  exposure_gain_min: 1.0
  exposure_gain_max: 1.0
charging:
  initial_percent: 0.0
""")
    config = load_patrol_config(path)

    assert config.retry.max_retries == 0
    assert config.capture.stable_linear_speed_mps == 0.0
    assert config.capture.stable_angular_speed_rps == 0.0
    assert config.capture.illumination_min_lux == 0.0
    assert config.capture.exposure_gain_min == 1.0
    assert config.capture.exposure_gain_max == 1.0
    assert config.charging.initial_percent == 0.0


# ---------------------------------------------------------------------------
# 补齐覆盖：全字段非默认值、非有限数字、航点与顶层未知字段
# ---------------------------------------------------------------------------

def test_load_config_reads_every_non_default_field(tmp_path):
    path = write_yaml(tmp_path, """\
frame_id: factory_map
output_dir: custom_patrol_out
robot:
  base_frame: go2_base
  camera_frame: go2_cam_optical
  camera_topic: /go2/camera/rgb
  odom_topic: /go2/odom
retry:
  max_retries: 3
  server_wait_timeout_s: 15.5
  navigation_timeout_s: 75.0
capture:
  settle_timeout_s: 4.5
  image_timeout_s: 2.5
  stable_linear_speed_mps: 0.08
  stable_angular_speed_rps: 0.12
  illumination_min_lux: 150.0
  illumination_max_lux: 950.0
  exposure_gain_min: 0.5
  exposure_gain_max: 3.5
  exposure_gain_step: 0.25
charging:
  duration_s: 25.0
  initial_percent: 42.5
  mode: manual
waypoints:
  - name: station_a
    device: press_01
    x: 1.25
    y: -2.5
    yaw: 1.2
    simulated_light_lux: 450.0
charging_point:
  name: dock_01
  device: dock_station
  x: -1.5
  y: 0.75
  yaw: -0.5
  simulated_light_lux: 180.0
""")
    config = load_patrol_config(path)

    expected_robot = RobotConfig(
        base_frame='go2_base',
        camera_frame='go2_cam_optical',
        camera_topic='/go2/camera/rgb',
        odom_topic='/go2/odom',
    )
    expected_retry = RetryConfig(
        max_retries=3,
        server_wait_timeout_s=15.5,
        navigation_timeout_s=75.0,
    )
    expected_capture = CaptureConfig(
        settle_timeout_s=4.5,
        image_timeout_s=2.5,
        stable_linear_speed_mps=0.08,
        stable_angular_speed_rps=0.12,
        illumination_min_lux=150.0,
        illumination_max_lux=950.0,
        exposure_gain_min=0.5,
        exposure_gain_max=3.5,
        exposure_gain_step=0.25,
    )
    expected_charging = ChargingConfig(
        duration_s=25.0,
        initial_percent=42.5,
        mode='manual',
    )
    expected_waypoint = Waypoint(
        name='station_a',
        x=1.25,
        y=-2.5,
        yaw=1.2,
        device='press_01',
        simulated_light_lux=450.0,
    )
    expected_charger = Waypoint(
        name='dock_01',
        x=-1.5,
        y=0.75,
        yaw=-0.5,
        device='dock_station',
        simulated_light_lux=180.0,
    )

    assert config.frame_id == 'factory_map'
    assert config.output_dir == 'custom_patrol_out'
    assert config.robot == expected_robot
    assert config.retry == expected_retry
    assert config.capture == expected_capture
    assert config.charging == expected_charging
    assert config.waypoints == (expected_waypoint,)
    assert config.charging_point == expected_charger

    # 确认测到的每个字段都真的偏离了默认值，防止用例本身退化回默认值
    default_robot = RobotConfig()
    default_retry = RetryConfig()
    default_capture = CaptureConfig()
    default_charging = ChargingConfig()
    assert config.frame_id != 'map'
    assert config.output_dir != 'patrol_results'
    for actual, default in (
        (config.robot, default_robot),
        (config.retry, default_retry),
        (config.capture, default_capture),
        (config.charging, default_charging),
    ):
        for field_name in actual.__dataclass_fields__:
            assert getattr(actual, field_name) != getattr(default, field_name)
    assert config.waypoints[0].yaw != 0.0
    assert config.waypoints[0].device != ''
    assert config.waypoints[0].simulated_light_lux != 300.0
    assert config.charging_point.yaw != 0.0
    assert config.charging_point.device != ''
    assert config.charging_point.simulated_light_lux != 300.0


@pytest.mark.parametrize('token', ['.inf', '-.inf', '.nan'])
@pytest.mark.parametrize(
    'yaml_template',
    [
        'waypoints:\n  - name: p1\n    x: {value}\n    y: 0.0\n',
        VALID_YAML + 'retry:\n  navigation_timeout_s: {value}\n',
        VALID_YAML + 'charging:\n  initial_percent: {value}\n',
        'waypoints:\n  - name: p1\n    x: 0.0\n    y: 0.0\n'
        '    simulated_light_lux: {value}\n',
    ],
)
def test_load_config_rejects_non_finite_numbers(tmp_path, token, yaml_template):
    path = write_yaml(tmp_path, yaml_template.format(value=token))
    with pytest.raises(WaypointConfigError, match='有限'):
        load_patrol_config(path)


def test_load_config_rejects_unknown_waypoint_key(tmp_path):
    path = write_yaml(tmp_path, """\
waypoints:
  - name: p1
    x: 0.0
    y: 0.0
    extra_flag: true
""")
    with pytest.raises(WaypointConfigError, match='未知字段.*extra_flag'):
        load_patrol_config(path)


@pytest.mark.parametrize(
    ('extra_yaml', 'bad_key'),
    [
        ('rety:\n  max_retries: 2\n', 'rety'),
        ('output_dIr: /tmp/out\n', 'output_dIr'),
    ],
)
def test_load_config_rejects_unknown_top_level_key(
        tmp_path, extra_yaml, bad_key):
    path = write_yaml(tmp_path, VALID_YAML + extra_yaml)
    with pytest.raises(WaypointConfigError, match=f'未知字段.*{bad_key}'):
        load_patrol_config(path)


# ---------------------------------------------------------------------------
# robot_profile：机器人配置与巡检配置解耦
# ---------------------------------------------------------------------------

def test_robot_profile_fills_robot_and_charging_defaults(tmp_path):
    path = write_yaml(tmp_path, VALID_YAML + 'robot_profile: go2_sim\n')

    config = load_patrol_config(path)

    assert config.robot_profile == 'go2_sim'
    assert config.robot == RobotConfig()
    assert config.charging.mode == 'simulated'


def test_robot_section_still_overrides_robot_profile(tmp_path):
    path = write_yaml(
        tmp_path,
        VALID_YAML + 'robot_profile: go2_sim\nrobot:\n  odom_topic: /odometry/filtered\n')

    config = load_patrol_config(path)

    assert config.robot.odom_topic == '/odometry/filtered'
    assert config.robot.base_frame == 'base_footprint'
    assert config.robot.camera_topic == '/front_camera/image_raw'


def test_real_robot_profile_uses_manual_charging(tmp_path):
    real_profile = PKG.parent / 'ros2_demo_rosdog_bringup' / 'config' / 'robot.yaml'
    path = write_yaml(tmp_path, f'robot_profile: {real_profile}\n' + VALID_YAML)

    config = load_patrol_config(path)

    assert config.charging.mode == 'manual'
    assert config.robot.odom_topic == '/odom'
    assert config.robot.base_frame == 'base_footprint'


def test_unknown_robot_profile_is_reported(tmp_path):
    path = write_yaml(tmp_path, VALID_YAML + 'robot_profile: missing_robot_profile\n')
    with pytest.raises(WaypointConfigError, match='robot_profile 读取失败'):
        load_patrol_config(path)


def test_charging_mode_rejects_unknown_value(tmp_path):
    path = write_yaml(tmp_path, VALID_YAML + 'charging:\n  mode: auto\n')
    with pytest.raises(WaypointConfigError, match='charging.mode'):
        load_patrol_config(path)
