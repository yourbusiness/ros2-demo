"""check_rules 的行为清单：体检每一项在什么条件下通过。"""
import math

import pytest
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan

from ros2_demo_go2_mapping import check_rules


def scan_message(valid=360, total=360, frame_id='base_scan'):
    msg = LaserScan()
    msg.header.frame_id = frame_id
    msg.angle_min = -math.pi
    msg.angle_max = math.pi
    msg.range_min = 0.15
    msg.range_max = 25.0
    msg.ranges = [2.0] * valid + [math.inf] * (total - valid)
    return msg


def map_message(width=400, height=300, resolution=0.05):
    msg = OccupancyGrid()
    msg.info.width = width
    msg.info.height = height
    msg.info.resolution = resolution
    return msg


def arrivals(rate, count=11):
    """按 rate 均匀到达的 count 个到达时刻。"""
    return [index / rate for index in range(count)]


# --------------------------------------------------------------------------
# 频率
# --------------------------------------------------------------------------
def test_rate_is_message_count_divided_by_time_span():
    assert check_rules.rate_hz(arrivals(10.0)) == pytest.approx(10.0)
    # 3 条消息 = 2 个间隔，铺在 0.5 s 上 → 4 Hz
    assert check_rules.rate_hz([0.0, 0.25, 0.5]) == pytest.approx(4.0)
    assert check_rules.rate_hz([0.0, 1.0, 1.5]) == pytest.approx(4.0 / 3.0)


def test_rate_is_zero_without_enough_messages():
    assert check_rules.rate_hz([]) == 0.0
    assert check_rules.rate_hz([1.0]) == 0.0
    assert check_rules.rate_hz([1.0, 1.0, 1.0]) == 0.0


# --------------------------------------------------------------------------
# 仿真时钟
# --------------------------------------------------------------------------
def test_clock_passes_when_advancing():
    result = check_rules.clock_result(arrivals(50.0))

    assert result.ok
    assert result.name == '仿真时钟'
    assert '50.0 Hz' in result.detail


def test_clock_fails_without_messages():
    result = check_rules.clock_result([])

    assert not result.ok
    assert '/clock' in result.detail


# --------------------------------------------------------------------------
# 激光雷达
# --------------------------------------------------------------------------
def test_scan_passes_with_expected_frame_enough_valid_points_and_rate():
    result = check_rules.scan_result(scan_message(), arrivals(10.0))

    assert result.ok
    assert result.name == '激光雷达'
    assert 'base_scan' in result.detail
    assert '360' in result.detail
    assert '10.0 Hz' in result.detail


def test_scan_fails_on_wrong_frame():
    result = check_rules.scan_result(
        scan_message(frame_id='base_link'), arrivals(10.0))

    assert not result.ok
    assert 'base_link' in result.detail


def test_scan_fails_when_too_few_valid_points():
    # 雷达全是 inf（量程外或没看到东西）是常见故障：有效点太少不算通过
    result = check_rules.scan_result(scan_message(valid=50), arrivals(10.0))

    assert not result.ok
    assert '50' in result.detail


def test_scan_fails_when_rate_too_low():
    result = check_rules.scan_result(scan_message(), arrivals(2.0))

    assert not result.ok
    assert '2.0 Hz' in result.detail


def test_scan_fails_without_message():
    result = check_rules.scan_result(None, [])

    assert not result.ok
    assert '/scan' in result.detail


# --------------------------------------------------------------------------
# 里程计
# --------------------------------------------------------------------------
def test_odom_passes_with_expected_frames_and_rate():
    result = check_rules.odom_result(
        'odom', 'base_footprint', arrivals(30.0))

    assert result.ok
    assert 'odom → base_footprint' in result.detail
    assert '30.0 Hz' in result.detail


def test_odom_fails_on_unexpected_frames():
    result = check_rules.odom_result('map', 'base_link', arrivals(30.0))

    assert not result.ok
    assert 'base_link' in result.detail


def test_odom_fails_when_rate_too_low():
    result = check_rules.odom_result(
        'odom', 'base_footprint', arrivals(3.0))

    assert not result.ok
    assert '3.0 Hz' in result.detail


def test_odom_fails_without_message():
    result = check_rules.odom_result(None, None, [])

    assert not result.ok
    assert '/odom' in result.detail


# --------------------------------------------------------------------------
# 关节状态
# --------------------------------------------------------------------------
def test_joints_passes_with_twelve_joints_and_rate():
    result = check_rules.joints_result(12, arrivals(30.0))

    assert result.ok
    assert '12' in result.detail
    assert '30.0 Hz' in result.detail


def test_joints_fails_with_wrong_joint_count():
    result = check_rules.joints_result(6, arrivals(30.0))

    assert not result.ok
    assert '6' in result.detail


def test_joints_fails_without_message():
    result = check_rules.joints_result(None, [])

    assert not result.ok
    assert '/joint_states' in result.detail


# --------------------------------------------------------------------------
# TF、地图、SLAM
# --------------------------------------------------------------------------
def test_tf_passes_when_map_to_scan_transform_is_available():
    result = check_rules.tf_result(True)

    assert result.ok
    assert 'map → base_scan' in result.detail


def test_tf_fails_when_transform_is_missing():
    result = check_rules.tf_result(False)

    assert not result.ok


def test_map_passes_when_larger_than_one_cell_at_five_centimetres():
    result = check_rules.map_result(map_message())

    assert result.ok
    assert '400' in result.detail
    assert '0.05' in result.detail


def test_map_fails_on_placeholder_map():
    # slam_toolbox 刚激活时发的是 1×1 的占位地图
    result = check_rules.map_result(map_message(width=1, height=1))

    assert not result.ok
    assert '1' in result.detail


def test_map_fails_on_wrong_resolution():
    result = check_rules.map_result(map_message(resolution=0.1))

    assert not result.ok


def test_map_fails_without_message():
    result = check_rules.map_result(None)

    assert not result.ok
    assert '/map' in result.detail


@pytest.mark.parametrize('state_id, expected', [(3, True), (0, False), (1, False), (2, False)])
def test_slam_passes_only_when_active(state_id, expected):
    result = check_rules.slam_result(state_id)

    assert result.ok is expected


def test_slam_fails_without_response():
    result = check_rules.slam_result(None)

    assert not result.ok
    assert 'slam_toolbox' in result.detail


# --------------------------------------------------------------------------
# 汇总
# --------------------------------------------------------------------------
def test_report_marks_each_line_and_declares_failure():
    results = [
        check_rules.clock_result(arrivals(50.0)),
        check_rules.tf_result(False),
    ]

    passed, lines = check_rules.report(results, elapsed=12.3, timeout=60.0)

    assert passed is False
    assert sum(line.startswith('[PASS]') for line in lines) == 1
    assert sum(line.startswith('[FAIL]') for line in lines) == 1
    assert any('未通过' in line for line in lines)
    assert any('1 项' in line for line in lines)
    assert any('60' in line for line in lines)


def test_report_declares_success_when_everything_passes():
    results = [check_rules.clock_result(arrivals(50.0)), check_rules.tf_result(True)]

    passed, lines = check_rules.report(results, elapsed=8.4, timeout=60.0)

    assert passed is True
    assert not any(line.startswith('[FAIL]') for line in lines)
    assert any('体检通过' in line for line in lines)


# --------------------------------------------------------------------------
# 机器人配置（RobotProfile）驱动判定，不再写死 Go2 的值
# --------------------------------------------------------------------------
def test_rules_use_profile_topics_frames_and_thresholds(tmp_path):
    from pathlib import Path
    from ros2_demo_robot_profile.robot_profile import load_robot_profile

    profile_path = Path(__file__).resolve().parents[2] / 'ros2_demo_rosdog_bringup' / 'config' / 'robot.yaml'
    profile = load_robot_profile(profile_path)

    scan = scan_message(frame_id='base_scan')
    assert check_rules.scan_result(scan, arrivals(10.0), profile).ok
    wrong_frame = scan_message(frame_id='base_link')
    result = check_rules.scan_result(wrong_frame, arrivals(10.0), profile)
    assert not result.ok and 'base_scan' in result.detail

    joints = check_rules.joints_result(15, arrivals(30.0), profile)
    assert joints.ok, '实机 profile 不强制关节个数，只要求有数据'

    odom = check_rules.odom_result('odom', 'base_footprint', arrivals(30.0), profile)
    assert odom.ok
    bad_odom = check_rules.odom_result('odom', 'base_link', arrivals(30.0), profile)
    assert not bad_odom.ok

    assert check_rules.tf_result(True, profile).detail.startswith('map → base_scan')
    assert check_rules.map_result(map_message(resolution=0.05), profile).ok
    assert not check_rules.map_result(map_message(resolution=0.1), profile).ok


def test_scan_result_checks_expected_points_when_profile_specifies_it():
    from ros2_demo_robot_profile.robot_profile import resolve_robot_profile

    profile = resolve_robot_profile('go2_sim')
    assert profile.sensors.scan_expected_points == 360
    result = check_rules.scan_result(
        scan_message(valid=180, total=180), arrivals(10.0), profile)
    assert not result.ok and '360 点' in result.detail
