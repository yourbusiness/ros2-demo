"""PatrolClient 的集成测试：假 Nav2 和假传感器跑在同一个 pytest 进程里，把整条巡检流程走一遍。

不启动 Gazebo。每个用例建一个客户端节点并在后台线程里 spin，巡检 run_mission() 在测试线程里同步跑完，
再用落盘的 records.jsonl / summary.json / PNG 核对结果。等条件一律用带截止时间的轮询。
假机器人是模块级的，整个模块只起停一次。需要先 source install/setup.bash。
"""
import json
import os
import threading

import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Image

from fake_robot import (
    IMAGE_HEIGHT,
    IMAGE_PIXELS,
    IMAGE_WIDTH,
    FakeWorld,
    decode_png,
    event_names,
    expected_pixels,
    read_events,
    read_summary,
    wait_for,
    write_config,
)
from ros2_demo_go2_patrol.image_io import save_image_png
from ros2_demo_go2_patrol.patrol_client import (
    PatrolClient,
    build_patrol_client,
    resolve_output_dir,
)
from ros2_demo_go2_patrol.patrol_config import WaypointConfigError, load_patrol_config
from ros2_demo_patrol.patrol_logic import yaw_to_quaternion

TWO_POINTS = [('pt_01', 1.0, 200.0), ('pt_02', 2.0, 200.0)]
FAKE_POSE = (1.25, -0.5, 1.5707963)


@pytest.fixture(scope='module')
def world():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    fake_world = FakeWorld()
    fake_world.start()
    yield fake_world
    fake_world.close()
    rclpy.try_shutdown()


@pytest.fixture
def make_client(world):
    """每个用例自己的客户端：先重置假机器人，再按配置建节点并在后台线程里 spin。"""
    created = []

    def factory(points, tmp_path, action_name='navigate_to_pose', **overrides) -> PatrolClient:
        world.reset()
        yaml_path = write_config(tmp_path, points, **overrides)
        client = PatrolClient(load_patrol_config(yaml_path), str(tmp_path / 'results'),
                              action_name=action_name)
        executor = SingleThreadedExecutor()
        executor.add_node(client)
        thread = threading.Thread(target=executor.spin, daemon=True)
        thread.start()
        created.append((client, executor, thread))
        return client

    yield factory

    for client, executor, thread in reversed(created):
        client.request_stop()
        executor.shutdown(timeout_sec=5.0)
        thread.join(timeout=5.0)
        client.destroy_node()


def point_result(summary, name):
    return next(point for point in summary['points'] if point['name'] == name)


def events_for(events, point_name):
    return [event for event in events if event['point'] == point_name]


def photo_path(client, name):
    return client.reporter.run_dir / 'images' / f'{name}.png'


def assert_in_order(events, expected):
    """expected 里的事件按顺序出现在 events 里（中间允许夹别的事件）。"""
    names = event_names(events)
    position = 0
    for name in expected:
        try:
            position = names.index(name, position) + 1
        except ValueError:
            pytest.fail(f'{name} 没有按顺序出现。期望顺序：{expected}；实际：{names}')


def test_png_helper_decodes_what_image_io_writes_and_rejects_corruption(tmp_path):
    message = Image()
    message.height, message.width = IMAGE_HEIGHT, IMAGE_WIDTH
    message.encoding, message.step = 'rgb8', IMAGE_WIDTH * 3
    message.data = IMAGE_PIXELS

    path = save_image_png(message, tmp_path / 'frame.png', 1.5)

    assert expected_pixels(1.0) == IMAGE_PIXELS
    assert decode_png(path) == (IMAGE_WIDTH, IMAGE_HEIGHT, expected_pixels(1.5))

    corrupted = bytearray(path.read_bytes())
    corrupted[16] ^= 0xff     # IHDR 数据的第一个字节
    (tmp_path / 'broken.png').write_bytes(bytes(corrupted))
    with pytest.raises(ValueError, match='CRC'):
        decode_png(tmp_path / 'broken.png')


# 1. 全程顺利
def test_full_success_captures_each_point_and_charges(world, make_client, tmp_path):
    client = make_client(TWO_POINTS, tmp_path)
    world.sensors.pose = FAKE_POSE

    assert client.run_mission() == 'succeeded'

    summary = read_summary(client.reporter.summary_path)
    assert summary['counts'] == {'total': 2, 'succeeded': 2, 'skipped': 0}
    charging = summary['charging']
    assert charging['status'] == 'charged'
    assert charging['battery_percent'] == 100.0
    assert charging['initial_percent'] == 35.0
    assert charging['simulated'] is True
    assert summary['recharge'] is None
    assert not (client.reporter.run_dir / 'progress.json').exists()

    assert [point['name'] for point in summary['points']] == ['pt_01', 'pt_02']
    qx, qy, qz, qw = yaw_to_quaternion(FAKE_POSE[2])
    for point in summary['points']:
        name = point['name']
        assert point['status'] == 'succeeded'
        assert point['device'] == 'device_a'
        assert point['photo'] == f'images/{name}.png'
        assert decode_png(photo_path(client, name)) == (
            IMAGE_WIDTH, IMAGE_HEIGHT, expected_pixels(1.0))
        assert point['exposure_gain'] == 1.0
        assert point['measurements']['simulated'] is True
        pose = point['actual_pose']
        assert pose['frame_id'] == 'map'
        assert pose['x'] == pytest.approx(FAKE_POSE[0])
        assert pose['y'] == pytest.approx(FAKE_POSE[1])
        assert pose['orientation']['x'] == pytest.approx(qx)
        assert pose['orientation']['y'] == pytest.approx(qy)
        assert pose['orientation']['z'] == pytest.approx(qz)
        assert pose['orientation']['w'] == pytest.approx(qw)

    events = read_events(client.reporter.records_path)
    assert event_names(events) == [
        'run_started',
        'point_started', 'navigation_started', 'navigation_succeeded', 'photo_saved',
        'point_started', 'navigation_started', 'navigation_succeeded', 'photo_saved',
        'return_started', 'navigation_started', 'navigation_succeeded', 'return_succeeded',
        'charging_started',
        'charging_progress', 'charging_progress', 'charging_progress',
        'charging_progress', 'charging_progress',
        'charging_complete', 'run_finished',
    ]
    assert [e['point'] for e in events if e['event'] == 'photo_saved'] == ['pt_01', 'pt_02']
    assert [e['battery_percent'] for e in events
            if e['event'] == 'charging_progress'] == [48.0, 61.0, 74.0, 87.0, 100.0]


# 2. 光照不足：调一次曝光再拍
def test_low_light_is_adjusted_then_captured(world, make_client, tmp_path):
    client = make_client([('pt_01', 1.0, 80.0), ('pt_02', 2.0, 200.0)], tmp_path)

    assert client.run_mission() == 'succeeded'

    summary = read_summary(client.reporter.summary_path)
    first = point_result(summary, 'pt_01')
    assert first['status'] == 'succeeded'
    assert first['exposure_gain'] == 1.5
    assert first['effective_lux'] == 120.0
    assert first['condition_adjustments'] == ['模拟光照不足：80.0 lux']
    assert decode_png(photo_path(client, 'pt_01')) == (
        IMAGE_WIDTH, IMAGE_HEIGHT, expected_pixels(1.5))
    # 曝光调整只影响当前点位
    assert point_result(summary, 'pt_02')['exposure_gain'] == 1.0

    assert_in_order(events_for(read_events(client.reporter.records_path), 'pt_01'),
                    ['condition_failed', 'condition_adjusted', 'photo_saved'])


# 3. 导航失败：重试一次，仍失败就跳过，继续下一个点
def test_navigation_failure_retries_once_then_skips_and_continues(world, make_client, tmp_path):
    client = make_client(TWO_POINTS, tmp_path)
    world.nav2.fail_x = {1.0}

    assert client.run_mission() == 'completed_with_skips'

    summary = read_summary(client.reporter.summary_path)
    assert summary['counts'] == {'total': 2, 'succeeded': 1, 'skipped': 1}
    first, second = summary['points']
    assert first['status'] == 'skipped'
    assert 'ABORTED' in first['reason']
    assert not photo_path(client, 'pt_01').exists()
    assert second['status'] == 'succeeded'
    assert summary['charging']['status'] == 'charged'

    events = events_for(read_events(client.reporter.records_path), 'pt_01')
    assert event_names(events) == [
        'point_started', 'navigation_started', 'navigation_failed',
        'navigation_started', 'navigation_failed', 'point_skipped']


# 4. 光照怎么调都不够：记录下来并跳过
def test_unrecoverable_low_light_is_recorded_and_skipped(world, make_client, tmp_path):
    client = make_client([('pt_01', 1.0, 20.0), ('pt_02', 2.0, 200.0)], tmp_path)

    assert client.run_mission() == 'completed_with_skips'

    summary = read_summary(client.reporter.summary_path)
    first = point_result(summary, 'pt_01')
    assert first['status'] == 'skipped'
    assert first['photo'] is None
    assert first['measurements'] is None
    assert '光照不足' in first['reason']
    assert not photo_path(client, 'pt_01').exists()
    assert point_result(summary, 'pt_02')['status'] == 'succeeded'

    events = events_for(read_events(client.reporter.records_path), 'pt_01')
    assert event_names(events)[-4:] == [
        'condition_failed', 'condition_adjusted', 'condition_failed', 'point_skipped']
    adjusted = next(e for e in events if e['event'] == 'condition_adjusted')
    assert (adjusted['previous_gain'], adjusted['exposure_gain']) == (1.0, 4.0)


# 5. 没有相机
def test_no_camera_skips_every_point_without_photos(world, make_client, tmp_path):
    client = make_client(TWO_POINTS, tmp_path)
    world.sensors.publish_camera = False

    assert client.run_mission() == 'completed_with_skips'

    summary = read_summary(client.reporter.summary_path)
    assert summary['counts'] == {'total': 2, 'succeeded': 0, 'skipped': 2}
    for point in summary['points']:
        assert point['status'] == 'skipped'
        assert '相机' in point['reason']
    assert list((client.reporter.run_dir / 'images').iterdir()) == []
    assert 'photo_saved' not in event_names(read_events(client.reporter.records_path))


# 6. 机器人一直没停稳
def test_robot_that_never_settles_is_skipped(world, make_client, tmp_path):
    client = make_client([('pt_01', 1.0, 200.0)], tmp_path)
    world.sensors.speed = (0.2, 0.0)

    assert client.run_mission() == 'completed_with_skips'

    first = point_result(read_summary(client.reporter.summary_path), 'pt_01')
    assert first['status'] == 'skipped'
    assert '停稳' in first['reason']


# 7. 回不到充电点
def test_return_failure_reports_charge_failed(world, make_client, tmp_path):
    client = make_client(TWO_POINTS, tmp_path)
    world.nav2.fail_x = {0.0}

    assert client.run_mission() == 'charge_failed'

    names = event_names(read_events(client.reporter.records_path))
    assert 'return_failed' in names
    assert 'charging_started' not in names
    assert 'charging_complete' not in names

    summary = read_summary(client.reporter.summary_path)
    assert all(point['status'] == 'succeeded' for point in summary['points'])
    charging = summary['charging']
    assert charging['status'] == 'not_reached'
    assert 'ABORTED' in charging['reason']


# 8. 导航超时：取消目标
def test_navigation_timeout_cancels_the_goal(world, make_client, tmp_path):
    client = make_client(TWO_POINTS, tmp_path, retry={'navigation_timeout_s': 1.0})
    world.nav2.delay_s = 10.0

    assert client.run_mission() == 'charge_failed'

    first = point_result(read_summary(client.reporter.summary_path), 'pt_01')
    assert first['status'] == 'skipped'
    assert '超时' in first['reason']
    failures = [e for e in events_for(read_events(client.reporter.records_path), 'pt_01')
                if e['event'] == 'navigation_failed']
    assert [e['attempt'] for e in failures] == [1, 2]
    assert all('超时' in e['reason'] for e in failures)
    wait_for(lambda: world.nav2.cancelled >= 2, '第 1 个点位两次超时的目标都被 Nav2 取消', 5.0)


# 9. 导航途中要求停止
def test_stop_request_mid_navigation_interrupts_and_cancels(world, make_client, tmp_path):
    client = make_client([('pt_01', 1.0, 200.0)], tmp_path)
    world.nav2.delay_s = 30.0
    records = client.reporter.records_path
    outcome = []
    worker = threading.Thread(target=lambda: outcome.append(client.run_mission()), daemon=True)
    worker.start()
    try:
        wait_for(lambda: 'navigation_started' in event_names(read_events(records)),
                 '客户端开始导航', 15.0)
        client.request_stop()
        worker.join(timeout=15.0)
    finally:
        client.request_stop()     # 断言失败时也保证巡检线程能停下来

    assert not worker.is_alive(), '发出停止请求后 run_mission() 没有结束'
    assert outcome == ['interrupted']
    wait_for(lambda: world.nav2.cancelled >= 1, '正在执行的导航目标被 Nav2 取消', 5.0)

    events = read_events(records)
    names = event_names(events)
    assert 'run_interrupted' in names
    assert [e['status'] for e in events if e['event'] == 'run_finished'] == ['interrupted']
    summary = read_summary(client.reporter.summary_path)
    assert summary['status'] == 'interrupted'
    assert summary['charging'] == {'status': 'not_started', 'battery_percent': None}


# 9b. 目标已经发出去、Nav2 还没应答的时候就要求停止：应答一到就要当场取消，不能留下无人看管的目标
def test_stop_request_while_goal_answer_is_in_flight_cancels_once_accepted(world, make_client, tmp_path):
    client = make_client([('pt_01', 1.0, 200.0)], tmp_path)
    world.nav2.delay_s = 30.0
    world.nav2.accept_delay_s = 0.3      # 应答比停止请求晚到
    records = client.reporter.records_path
    outcome = []
    worker = threading.Thread(target=lambda: outcome.append(client.run_mission()), daemon=True)
    worker.start()
    try:
        wait_for(lambda: 'navigation_started' in event_names(read_events(records)),
                 '客户端发出导航目标', 15.0)
        client.request_stop()
        worker.join(timeout=15.0)
    finally:
        client.request_stop()

    assert not worker.is_alive(), '发出停止请求后 run_mission() 没有结束'
    assert outcome == ['interrupted']
    failures = [e for e in events_for(read_events(records), 'pt_01')
                if e['event'] == 'navigation_failed']
    assert len(failures) == 1
    # 这是被中断，不是“等待应答超时”；而且取消必须在 run_mission() 返回之前就已经发出
    assert failures[0]['reason'] == '巡检被中断，已取消导航目标'
    wait_for(lambda: world.nav2.cancelled >= 1, '晚到的目标应答被当场取消', 5.0)


# 9c. 最后一个点的巡检阶段要求停止：直接结束，不能再去充电点
def test_stop_request_during_last_point_inspection_does_not_go_to_charger(
        world, make_client, tmp_path):
    client = make_client([('pt_01', 1.0, 200.0)], tmp_path)
    world.sensors.speed = (0.2, 0.0)      # 一直没停稳：_inspect 会停在“等停稳”这一步
    records = client.reporter.records_path
    outcome = []
    worker = threading.Thread(target=lambda: outcome.append(client.run_mission()), daemon=True)
    worker.start()
    try:
        wait_for(lambda: 'navigation_succeeded' in event_names(read_events(records)),
                 '到达最后一个巡检点', 15.0)
        client.request_stop()
        worker.join(timeout=15.0)
    finally:
        client.request_stop()

    assert not worker.is_alive(), '发出停止请求后 run_mission() 没有结束'
    assert outcome == ['interrupted']
    events = read_events(records)
    names = event_names(events)
    assert 'run_interrupted' in names
    assert 'return_started' not in names, '巡检被中断后不应该再发起返航'
    assert not [e for e in events
                if e['event'] == 'navigation_started' and e['target']['x'] == 0.0], \
        '巡检被中断后不应该再给充电点发导航目标'
    summary = read_summary(client.reporter.summary_path)
    assert summary['status'] == 'interrupted'
    assert summary['charging'] == {'status': 'not_started', 'battery_percent': None}


# 10. Nav2 没有起来：让客户端去找一个没人提供服务的动作名（不去撤掉假 Nav2 再等 ROS 图更新，
#     那样的等待会受发现时序影响）
def test_missing_nav2_fails_before_visiting_any_point(world, make_client, tmp_path):
    client = make_client([('pt_01', 1.0, 200.0)], tmp_path,
                         action_name='/navigate_to_pose_nobody_offers',
                         retry={'server_wait_timeout_s': 1.0})
    assert client.run_mission() == 'failed'

    names = event_names(read_events(client.reporter.records_path))
    assert 'run_failed' in names
    assert 'point_started' not in names
    summary = read_summary(client.reporter.summary_path)
    assert summary['status'] == 'failed'
    assert summary['counts'] == {'total': 0, 'succeeded': 0, 'skipped': 0}


# 11. 配置有问题：不建结果目录
def test_missing_waypoints_file_raises_before_creating_results(tmp_path):
    with pytest.raises(WaypointConfigError, match='不存在'):
        build_patrol_client(str(tmp_path / 'missing.yaml'), str(tmp_path / 'results'))

    assert list(tmp_path.iterdir()) == []


def test_resolve_output_dir(tmp_path, monkeypatch):
    monkeypatch.delenv('GO2_PATROL_WS_ROOT', raising=False)
    assert resolve_output_dir('/abs/results') == '/abs/results'
    assert resolve_output_dir('patrol_results') == os.path.abspath('patrol_results')

    monkeypatch.setenv('GO2_PATROL_WS_ROOT', str(tmp_path))
    assert resolve_output_dir('patrol_results') == str(tmp_path / 'patrol_results')
    assert resolve_output_dir('/abs/results') == '/abs/results'


# 12. 实机/手动充电模式：回到充电点后如实记录，不伪造充满
def test_manual_charging_mode_records_manual_required(world, make_client, tmp_path):
    client = make_client(TWO_POINTS, tmp_path, charging={'mode': 'manual'})

    assert client.run_mission() == 'succeeded'

    summary = read_summary(client.reporter.summary_path)
    assert summary['charging'] == {
        'status': 'manual', 'battery_percent': None, 'simulated': False}
    events = read_events(client.reporter.records_path)
    names = event_names(events)
    assert 'charging_manual_required' in names
    assert 'charging_started' not in names and 'charging_complete' not in names


# 13. 里程计话题来自配置，不写死 /odom
def test_odom_subscription_uses_configured_topic(world, make_client, tmp_path):
    client = make_client(
        TWO_POINTS, tmp_path, robot={'odom_topic': '/odometry/filtered'})

    topics = {subscription.topic_name for subscription in client.subscriptions}
    assert '/odometry/filtered' in topics
    assert '/odom' not in topics


# 14. 中途电量不足：记录进度 → 返回充电点模拟充电 → 从下一个未完成点位继续
def test_midrun_low_battery_saves_progress_charges_and_resumes(world, make_client, tmp_path):
    points = [('pt_01', 1.0, 200.0), ('pt_02', 2.0, 200.0), ('pt_03', 3.0, 200.0)]
    client = make_client(points, tmp_path, low_battery={
        'after_waypoint': 'pt_01', 'battery_percent': 15.0, 'threshold_percent': 20.0})
    world.sensors.pose = FAKE_POSE

    assert client.run_mission() == 'succeeded'

    events = read_events(client.reporter.records_path)
    assert event_names(events) == [
        'run_started',
        'point_started', 'navigation_started', 'navigation_succeeded', 'photo_saved',
        'battery_low', 'progress_saved',
        'recharge_started', 'navigation_started', 'navigation_succeeded', 'recharge_succeeded',
        'charging_started',
        'charging_progress', 'charging_progress', 'charging_progress',
        'charging_progress', 'charging_progress',
        'charging_complete',
        'resume_started',
        'point_started', 'navigation_started', 'navigation_succeeded', 'photo_saved',
        'point_started', 'navigation_started', 'navigation_succeeded', 'photo_saved',
        'return_started', 'navigation_started', 'navigation_succeeded', 'return_succeeded',
        'charging_started',
        'charging_progress', 'charging_progress', 'charging_progress',
        'charging_progress', 'charging_progress',
        'charging_complete', 'run_finished',
    ]
    # 每个点只巡检一次，顺序不变
    assert [e['point'] for e in events if e['event'] == 'point_started'] == [
        'pt_01', 'pt_02', 'pt_03']
    assert event_names([e for e in events if e['event'] == 'photo_saved']) == ['photo_saved'] * 3

    low = next(e for e in events if e['event'] == 'battery_low')
    assert low['point'] == 'pt_01'
    assert low['battery_percent'] == 15.0 and low['threshold_percent'] == 20.0
    assert low['simulated'] is True
    saved = next(e for e in events if e['event'] == 'progress_saved')
    assert (saved['file'], saved['completed'], saved['total'], saved['remaining'],
            saved['next_waypoint']) == ('progress.json', 1, 3, 2, 'pt_02')
    resume = next(e for e in events if e['event'] == 'resume_started')
    assert (resume['point'], resume['index'], resume['total'], resume['remaining']) == (
        'pt_02', 2, 3, 2)

    mid_charging = [e for e in events if e.get('reason') == 'low_battery'
                    and e['event'].startswith('charging_')]
    assert [e['battery_percent'] for e in mid_charging if e['event'] == 'charging_progress'] == [
        32.0, 49.0, 66.0, 83.0, 100.0]
    final_progress = [e['battery_percent'] for e in events
                      if e['event'] == 'charging_progress' and e.get('reason') != 'low_battery']
    assert final_progress == [48.0, 61.0, 74.0, 87.0, 100.0]

    summary = read_summary(client.reporter.summary_path)
    assert summary['counts'] == {'total': 3, 'succeeded': 3, 'skipped': 0}
    assert summary['status'] == 'succeeded'
    assert summary['charging']['initial_percent'] == 35.0
    recharge = summary['recharge']
    assert recharge['reason'] == 'low_battery'
    assert recharge['triggered_after'] == 'pt_01'
    assert recharge['battery_percent'] == 15.0 and recharge['threshold_percent'] == 20.0
    assert recharge['status'] == 'charged'
    assert recharge['next_waypoint'] == 'pt_02'
    assert recharge['remaining'] == ['pt_02', 'pt_03']
    assert recharge['progress_file'] == 'progress.json'
    assert recharge['charging']['status'] == 'charged'
    assert recharge['charging']['initial_percent'] == 15.0
    assert recharge['charging']['battery_percent'] == 100.0
    assert recharge['charging']['simulated'] is True

    progress = json.loads((client.reporter.run_dir / 'progress.json').read_text(encoding='utf-8'))
    assert progress['phase'] == 'resumed'
    assert progress['battery_percent'] == 100.0
    assert progress['completed'] == [
        {'name': 'pt_01', 'status': 'succeeded', 'photo': 'images/pt_01.png'}]
    assert progress['remaining'] == ['pt_02', 'pt_03']
    assert progress['next_waypoint'] == 'pt_02'
    assert 'resumed_at' in progress
    for name in ('pt_01', 'pt_02', 'pt_03'):
        assert photo_path(client, name).exists()


# 15. 触发点本身被跳过：处理完该点后照样触发电量不足
def test_low_battery_triggers_even_when_the_trigger_point_is_skipped(
        world, make_client, tmp_path):
    client = make_client(TWO_POINTS, tmp_path, low_battery={
        'after_waypoint': 'pt_01', 'battery_percent': 15.0, 'threshold_percent': 20.0})
    world.nav2.fail_x = {1.0}

    assert client.run_mission() == 'completed_with_skips'

    events = read_events(client.reporter.records_path)
    assert_in_order(events, ['point_skipped', 'battery_low', 'progress_saved',
                             'recharge_started', 'recharge_succeeded',
                             'charging_complete', 'resume_started', 'point_started'])
    summary = read_summary(client.reporter.summary_path)
    assert summary['counts'] == {'total': 2, 'succeeded': 1, 'skipped': 1}
    assert summary['recharge']['status'] == 'charged'
    progress = json.loads((client.reporter.run_dir / 'progress.json').read_text(encoding='utf-8'))
    assert progress['completed'] == [{'name': 'pt_01', 'status': 'skipped', 'photo': None}]
    assert progress['remaining'] == ['pt_02']


# 16. 中途返航充电点失败：状态 recharge_failed，剩余点位不巡检
def test_midrun_recharge_return_failure_stops_with_recharge_failed(world, make_client, tmp_path):
    client = make_client(TWO_POINTS, tmp_path, low_battery={
        'after_waypoint': 'pt_01', 'battery_percent': 15.0, 'threshold_percent': 20.0})
    world.nav2.fail_x = {0.0}

    assert client.run_mission() == 'recharge_failed'

    events = read_events(client.reporter.records_path)
    names = event_names(events)
    assert 'recharge_started' in names and 'recharge_failed' in names
    assert 'charging_started' not in names and 'charging_complete' not in names
    assert [e['point'] for e in events if e['event'] == 'point_started'] == ['pt_01']
    summary = read_summary(client.reporter.summary_path)
    assert summary['status'] == 'recharge_failed'
    assert summary['points'] and summary['points'][0]['name'] == 'pt_01'
    assert summary['charging'] == {'status': 'not_started', 'battery_percent': None}
    recharge = summary['recharge']
    assert recharge['status'] == 'not_reached'
    assert 'ABORTED' in recharge['reason']
    assert recharge['remaining'] == ['pt_02']
    progress = json.loads((client.reporter.run_dir / 'progress.json').read_text(encoding='utf-8'))
    assert progress['phase'] == 'recharging'
    assert progress['remaining'] == ['pt_02']


# 17. 中途充电过程中按 Ctrl-C：状态 interrupted，progress.json 保留
def test_stop_during_midrun_charging_interrupts_and_keeps_progress(
        world, make_client, tmp_path):
    client = make_client(TWO_POINTS, tmp_path, low_battery={
        'after_waypoint': 'pt_01', 'battery_percent': 15.0, 'threshold_percent': 20.0},
        charging={'duration_s': 5.0})
    records = client.reporter.records_path
    outcome = []
    worker = threading.Thread(target=lambda: outcome.append(client.run_mission()), daemon=True)
    worker.start()
    try:
        wait_for(lambda: 'charging_started' in event_names(read_events(records)),
                 '开始中途模拟充电', 15.0)
        client.request_stop()
        worker.join(timeout=15.0)
    finally:
        client.request_stop()

    assert not worker.is_alive()
    assert outcome == ['interrupted']
    events = read_events(records)
    names = event_names(events)
    assert 'run_interrupted' in names
    assert [e['point'] for e in events if e['event'] == 'point_started'] == ['pt_01']
    summary = read_summary(client.reporter.summary_path)
    assert summary['status'] == 'interrupted'
    assert summary['recharge']['status'] == 'interrupted'
    assert summary['recharge']['charging']['status'] == 'interrupted'
    assert summary['charging'] == {'status': 'not_started', 'battery_percent': None}
    progress = json.loads((client.reporter.run_dir / 'progress.json').read_text(encoding='utf-8'))
    assert progress['phase'] == 'recharging'
    assert progress['remaining'] == ['pt_02']
