"""巡检监控的测试：进度累计、事件行、位姿行，以及“只读”这条约定。

直接调用节点的回调，不依赖定时器和线程。需要先 source ROS（00_selftest.sh 会做）。
"""
import json
import math
from pathlib import Path

import pytest
import rclpy
from geometry_msgs.msg import TransformStamped
from std_msgs.msg import String

from ros2_demo_go2_patrol import patrol_client, patrol_monitor, reporting
from ros2_demo_go2_patrol.patrol_config import load_patrol_config
from ros2_demo_patrol.patrol_logic import yaw_to_quaternion

PKG = Path(__file__).resolve().parents[1]
GO2_CONFIG = PKG / 'config' / 'go2_factory_20x15.yaml'


@pytest.fixture
def monitor():
    rclpy.init()
    # 定时器间隔取得很大：测试里直接调用回调，不让它自己触发
    node = patrol_monitor.PatrolMonitor(interval_s=1000.0)
    yield node
    node.destroy_node()
    rclpy.try_shutdown()


def event(**record):
    return String(data=json.dumps(record))


def test_state_tracks_progress_from_events():
    state = patrol_monitor.MonitorState()
    state.update({'event': 'point_started', 'point': 'p3', 'index': 3, 'total': 12})
    state.update({'event': 'photo_saved', 'point': 'p1'})
    state.update({'event': 'photo_saved', 'point': 'p2'})
    state.update({'event': 'point_skipped', 'point': 'p3', 'reason': 'r'})
    state.update({'event': 'charging_progress', 'battery_percent': 55.0})
    state.update({'event': 'run_finished', 'status': 'completed_with_skips'})

    assert state.progress() == ('进度 3/12（p3）   成功 2  跳过 1   '
                                '电量 55%（模拟）   状态 completed_with_skips')


def test_state_progress_starts_empty():
    assert patrol_monitor.MonitorState().progress() == '成功 0  跳过 0'


def test_state_shows_battery_from_low_battery_event():
    state = patrol_monitor.MonitorState()
    state.update({'event': 'battery_low', 'battery_percent': 15.0})

    assert '电量 15%（模拟）' in state.progress()
    state.update({'event': 'charging_complete', 'battery_percent': 100.0})
    assert '电量 100%（模拟）' in state.progress()


def test_state_resets_when_a_new_run_starts():
    state = patrol_monitor.MonitorState()
    state.update({'event': 'point_started', 'point': 'p1', 'index': 1, 'total': 2})
    state.update({'event': 'photo_saved', 'point': 'p1'})
    state.update({'event': 'charging_complete', 'battery_percent': 100.0})
    state.update({'event': 'run_finished', 'status': 'succeeded'})

    state.update({'event': 'run_started', 'total': 2, 'charging_point': 'charger'})

    assert state.progress() == '进度 0/2   成功 0  跳过 0'


def test_event_is_printed_as_one_line_and_counted(monitor, capsys):
    monitor._on_event(event(event='point_skipped', point='machine_se_left', reason='导航没有完成',
                            timestamp='2026-12-14T12:00:00+08:00'))

    out = capsys.readouterr().out
    assert '[12:00:00]' in out and '跳过 machine_se_left：导航没有完成' in out
    assert monitor.state.skipped == 1


def test_event_that_is_not_json_is_ignored_without_crashing(monitor, capsys):
    monitor._on_event(String(data='这不是 JSON'))

    assert capsys.readouterr().out == ''
    assert monitor.state.skipped == 0 and monitor.state.succeeded == 0


def test_midrun_recharge_events_are_printed_and_update_battery(monitor, capsys):
    monitor._on_event(event(event='battery_low', point='machine_nc_left',
                            battery_percent=15.0, threshold_percent=20.0, simulated=True,
                            timestamp='2026-12-16T12:24:31+08:00'))

    out = capsys.readouterr().out
    assert '电量不足（模拟）：15% < 20%' in out
    assert monitor.state.battery_percent == 15.0


def test_pose_is_printed_from_tf(monitor, capsys):
    transform = TransformStamped()
    transform.header.frame_id = 'map'
    transform.child_frame_id = 'base_footprint'
    transform.transform.translation.x = 1.25
    transform.transform.translation.y = -0.5
    (qx, qy, qz, qw) = yaw_to_quaternion(math.pi / 2.0)
    (transform.transform.rotation.x, transform.transform.rotation.y,
     transform.transform.rotation.z, transform.transform.rotation.w) = (qx, qy, qz, qw)
    monitor._tf_buffer.set_transform(transform, 'test')

    monitor._print_pose()

    out = capsys.readouterr().out
    assert '位姿 x=1.25 y=-0.50 朝向 90.0°' in out
    assert '成功 0  跳过 0' in out
    assert '等待定位' not in out


def test_missing_tf_is_reported_once_until_the_next_event(monitor, capsys):
    monitor._print_pose()
    monitor._print_pose()
    assert capsys.readouterr().out.count('等待定位') == 1

    monitor._on_event(event(event='run_started', total=12, charging_point='charger',
                            timestamp='2026-12-14T12:00:00+08:00'))
    capsys.readouterr()
    monitor._print_pose()
    assert capsys.readouterr().out.count('等待定位') == 1


def test_pose_line_formats_yaw_in_degrees():
    state = patrol_monitor.MonitorState(total=12, index=4, point='p4', succeeded=3)

    line = patrol_monitor.pose_line(-0.654, 0.4, math.pi / 2.0, state)

    assert line == '位姿 x=-0.65 y=0.40 朝向 90.0°   进度 4/12（p4）   成功 3  跳过 0'


def test_monitor_is_read_only():
    """只读：除了 rclpy 每个节点都自带的日志和参数事件发布器之外，没有任何发布器、服务或客户端。"""
    rclpy.init()
    node = patrol_monitor.PatrolMonitor(interval_s=1000.0)
    try:
        built_in = {'/rosout', '/parameter_events'}
        assert {publisher.topic_name for publisher in node.publishers} <= built_in
        assert sorted(subscription.topic_name for subscription in node.subscriptions) == [
            '/patrol/event', '/tf', '/tf_static']       # 巡检事件，加上查位姿用的 TF
        for service in node.services:
            assert service.service_name.startswith('/go2_patrol_monitor/'), service.service_name
        assert list(node.clients) == []
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def test_monitor_and_client_share_one_event_topic():
    assert patrol_monitor.EVENT_TOPIC == reporting.EVENT_TOPIC == patrol_client.EVENT_TOPIC


def test_frames_match_the_patrol_config():
    config = load_patrol_config(GO2_CONFIG)

    assert config.frame_id == patrol_monitor.MAP_FRAME
    assert config.robot.base_frame == patrol_monitor.BASE_FRAME


def test_parse_args_reads_the_interval_and_skips_ros_args():
    args = patrol_monitor.parse_args(['--interval', '1', '--ros-args', '-r', '__node:=monitor'])

    assert args.interval == 1.0
    assert patrol_monitor.parse_args([]).interval == patrol_monitor.DEFAULT_INTERVAL_S
    with pytest.raises(SystemExit):
        patrol_monitor.parse_args(['--interval', '0'])
