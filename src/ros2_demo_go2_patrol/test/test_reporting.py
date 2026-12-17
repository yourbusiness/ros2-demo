"""巡检事件记录、模拟读数与总结落盘的单元测试（不需要 ROS）。"""

from datetime import datetime
import json
import math
import re

import pytest

from ros2_demo_patrol.patrol_logic import yaw_to_quaternion
from ros2_demo_go2_patrol.reporting import (
    SIMULATED_MEASUREMENT_RANGES,
    RunReporter,
    format_charging_line,
    format_event,
    format_point_line,
    format_recharge_line,
    new_run_id,
    simulated_measurements,
    wall_time,
    yaw_from_quaternion,
)

STAMP = '2026-12-14T12:34:56+08:00'


def _pose_dict(x: float, y: float, yaw_rad: float) -> dict:
    qx, qy, qz, qw = yaw_to_quaternion(yaw_rad)
    return {
        'x': x,
        'y': y,
        'orientation': {'x': qx, 'y': qy, 'z': qz, 'w': qw},
    }


def test_wall_time_and_new_run_id_format():
    ts = wall_time()
    parsed = datetime.fromisoformat(ts)
    assert parsed.tzinfo is not None
    run_id = new_run_id()
    assert re.fullmatch(r'\d{8}_\d{6}_\d{6}', run_id)


def test_simulated_measurements_reproducible_distinct_and_in_range():
    first = simulated_measurements('run_001', 'pt_01')
    repeat = simulated_measurements('run_001', 'pt_01')
    other = simulated_measurements('run_001', 'pt_02')

    assert first == repeat
    assert first != other
    assert first['simulated'] is True
    for key, (low, high) in SIMULATED_MEASUREMENT_RANGES.items():
        assert low <= first[key] <= high
        assert low <= other[key] <= high


def test_yaw_from_quaternion_matches_yaw_to_quaternion():
    assert math.degrees(yaw_from_quaternion(*yaw_to_quaternion(0.0))) == pytest.approx(0.0)
    assert math.degrees(
        yaw_from_quaternion(*yaw_to_quaternion(math.pi / 2.0))
    ) == pytest.approx(90.0)
    assert math.degrees(
        yaw_from_quaternion(*yaw_to_quaternion(math.pi))
    ) == pytest.approx(180.0)
    assert math.degrees(
        yaw_from_quaternion(*yaw_to_quaternion(-math.pi / 2.0))
    ) == pytest.approx(-90.0)


def test_run_reporter_emits_jsonl_lines(tmp_path):
    reporter = RunReporter(tmp_path, '20261214_120000_000001')
    assert (reporter.run_dir / 'images').is_dir()

    first = reporter.emit('run_started', note='开始巡检')
    second = reporter.emit('waypoint_reached', point='pt_01', attempt=1, distance_m=0.04)

    lines = reporter.records_path.read_text(encoding='utf-8').splitlines()
    assert len(lines) == 2
    parsed = [json.loads(line) for line in lines]
    assert parsed == [first, second]
    assert parsed[0]['run_id'] == '20261214_120000_000001'
    assert parsed[0]['event'] == 'run_started'
    assert parsed[0]['point'] is None
    assert parsed[0]['attempt'] == 0
    assert parsed[0]['note'] == '开始巡检'
    assert parsed[1]['event'] == 'waypoint_reached'
    assert parsed[1]['point'] == 'pt_01'
    assert parsed[1]['attempt'] == 1
    assert parsed[1]['distance_m'] == 0.04


def test_run_reporter_finish_writes_summary_without_tmp(tmp_path):
    reporter = RunReporter(tmp_path, 'run_ok')
    point = {
        'name': 'pt_01',
        'status': 'succeeded',
        'actual_pose': _pose_dict(1.25, -2.5, 0.0),
        'photo': 'images/pt_01.png',
    }
    charging = {'status': 'succeeded', 'final_percent': 100.0}

    reporter.add_point_result(point)
    summary = reporter.finish('succeeded', charging)

    assert summary['counts'] == {'total': 1, 'succeeded': 1, 'skipped': 0}
    assert summary['charging'] == charging
    assert summary['recharge'] is None
    assert summary['points'] == [point]

    on_disk = json.loads(reporter.summary_path.read_text(encoding='utf-8'))
    assert on_disk == summary
    assert list(reporter.run_dir.glob('*.tmp')) == []


def test_run_reporter_counts_skipped_points(tmp_path):
    reporter = RunReporter(tmp_path, 'run_partial')
    reporter.add_point_result({'name': 'pt_01', 'status': 'succeeded'})
    reporter.add_point_result({'name': 'pt_02', 'status': 'skipped', 'reason': '导航超时'})
    reporter.add_point_result({'name': 'pt_03', 'status': 'skipped', 'reason': '光照不足'})

    summary = reporter.finish('completed_with_skips', {'status': 'succeeded'})
    assert summary['counts'] == {'total': 3, 'succeeded': 1, 'skipped': 2}


def test_duplicate_run_id_raises_and_preserves_existing_files(tmp_path):
    first = RunReporter(tmp_path, 'run_dup')
    first.emit('run_started')
    first.finish('succeeded', {'status': 'succeeded'})
    original_records = first.records_path.read_text(encoding='utf-8')
    original_summary = first.summary_path.read_text(encoding='utf-8')

    with pytest.raises(FileExistsError):
        RunReporter(tmp_path, 'run_dup')

    assert first.records_path.read_text(encoding='utf-8') == original_records
    assert first.summary_path.read_text(encoding='utf-8') == original_summary


def test_run_reporter_writes_progress_atomically_and_overwrites(tmp_path):
    reporter = RunReporter(tmp_path, 'run_progress')
    first = {'phase': 'recharging', 'battery_percent': 15.0, 'remaining': ['pt_02']}
    reporter.write_progress(first)

    assert reporter.progress_path == reporter.run_dir / 'progress.json'
    assert json.loads(reporter.progress_path.read_text(encoding='utf-8')) == first
    assert list(reporter.run_dir.glob('*.tmp')) == []

    second = {**first, 'phase': 'resumed', 'battery_percent': 100.0}
    reporter.write_progress(second)
    assert json.loads(reporter.progress_path.read_text(encoding='utf-8')) == second


def test_run_reporter_finish_records_midrun_recharge(tmp_path):
    reporter = RunReporter(tmp_path, 'run_recharge')
    recharge = {'reason': 'low_battery', 'status': 'charged', 'battery_percent': 15.0}

    summary = reporter.finish('succeeded', {'status': 'charged'}, recharge)

    assert summary['recharge'] == recharge
    assert json.loads(reporter.summary_path.read_text(encoding='utf-8'))['recharge'] == recharge


def test_format_point_line_succeeded_without_and_with_adjustments():
    plain = {
        'name': 'pt_01',
        'status': 'succeeded',
        'actual_pose': _pose_dict(1.5, -2.25, math.pi / 2.0),
        'photo': 'images/pt_01.png',
        'exposure_gain': 1.0,
        'condition_adjustments': [],
    }
    plain_line = format_point_line(plain)
    assert 'pt_01' in plain_line
    assert '成功' in plain_line
    assert 'x=1.50' in plain_line and 'y=-2.25' in plain_line
    assert '90.0°' in plain_line
    assert 'images/pt_01.png' in plain_line
    assert '曝光' not in plain_line

    adjusted = {
        **plain,
        'name': 'pt_02',
        'exposure_gain': 1.5,
        'condition_adjustments': ['模拟光照不足：80.0 lux'],
    }
    adjusted_line = format_point_line(adjusted)
    assert 'pt_02' in adjusted_line
    assert 'images/pt_01.png' in adjusted_line
    assert '曝光 ×1.5' in adjusted_line
    assert '模拟光照不足：80.0 lux' in adjusted_line


def test_format_point_line_skipped():
    line = format_point_line({'name': 'pt_09', 'status': 'skipped', 'reason': '导航失败'})
    assert 'pt_09' in line
    assert '跳过' in line
    assert '导航失败' in line


# ---------- 终端输出：一条事件一行（format_event）----------

def event_record(event, point=None, attempt=0, **fields):
    """和 RunReporter.emit 写出来一样的事件记录。"""
    return {'run_id': 'run_1', 'timestamp': STAMP, 'event': event,
            'point': point, 'attempt': attempt, **fields}


@pytest.mark.parametrize('record, expected', [
    (event_record('run_started', total=12, charging_point='charger'),
     '[12:34:56] 开始巡检：12 个点位，充电点 charger'),
    (event_record('point_started', 'pt_01', index=3, total=12, device='machine_nw'),
     '[12:34:56] 前往第 3/12 个巡检点 pt_01（machine_nw）'),
    (event_record('point_started', 'pt_01', index=1, total=2, device=''),
     '[12:34:56] 前往第 1/2 个巡检点 pt_01（未标注设备）'),
    (event_record('navigation_started', 'pt_01', 2,
                  target={'x': 1.5, 'y': -2.25, 'yaw': math.pi / 2}),
     '[12:34:56]   导航（第 2 次）→ x=1.50 y=-2.25 朝向 90°'),
    (event_record('navigation_succeeded', 'pt_01', 1, elapsed_s=12.3),
     '[12:34:56]   到点（第 1 次，用时 12.3 s）'),
    (event_record('navigation_failed', 'pt_01', 2, elapsed_s=3.5,
                  reason='导航没有完成：失败（ABORTED）'),
     '[12:34:56]   导航没成功（第 2 次，用时 3.5 s）：导航没有完成：失败（ABORTED）'),
    (event_record('condition_failed', 'pt_01', 1, reason='机器人尚未停稳',
                  effective_lux=200.0, exposure_gain=1.0),
     '[12:34:56]   巡检条件不满足（第 1 次）：机器人尚未停稳'),
    (event_record('condition_adjusted', 'pt_01', 1, previous_gain=1.0, exposure_gain=1.5),
     '[12:34:56]   调整曝光增益：1 → 1.5，重试'),
    (event_record('capture_failed', 'pt_01', 1,
                  reason='CaptureError: 拍照时没有相机图像'),
     '[12:34:56]   拍照存档失败（第 1 次）：CaptureError: 拍照时没有相机图像'),
    (event_record('photo_saved', 'pt_01', 2, photo='images/pt_01.png', exposure_gain=1.5,
                  effective_lux=120.0, pose={'x': 1.25, 'y': -0.5},
                  measurements={'simulated': True}),
     '[12:34:56]   已拍照：images/pt_01.png（曝光 ×1.5，位姿 x=1.25 y=-0.50）'),
    (event_record('point_skipped', 'pt_01', reason='模拟光照不足：80.0 lux'),
     '[12:34:56]   跳过 pt_01：模拟光照不足：80.0 lux'),
    (event_record('return_started', 'charger'),
     '[12:34:56] 返回充电点 charger'),
    (event_record('return_succeeded', 'charger'),
     '[12:34:56]   已回到充电点 charger'),
    (event_record('return_failed', 'charger', reason='导航没有完成：失败（ABORTED）'),
     '[12:34:56]   没有回到充电点 charger：导航没有完成：失败（ABORTED）'),
    (event_record('battery_low', 'machine_nc_left', battery_percent=15.0,
                  threshold_percent=20.0, simulated=True),
     '[12:34:56]   电量不足（模拟）：15% < 20%，先记录进度再返回充电'),
    (event_record('progress_saved', 'machine_nc_left', file='progress.json',
                  completed=1, total=2, remaining=1, next_waypoint='pt_02'),
     '[12:34:56]   已记录巡检进度：已完成 1/2，剩余 1 个点，下一个 pt_02（progress.json）'),
    (event_record('recharge_started', 'charger', reason='low_battery'),
     '[12:34:56]   中途返航充电：返回充电点 charger'),
    (event_record('recharge_succeeded', 'charger'),
     '[12:34:56]   已回到充电点 charger'),
    (event_record('recharge_failed', 'charger', reason='导航没有完成：失败（ABORTED）'),
     '[12:34:56]   没有回到充电点 charger：导航没有完成：失败（ABORTED）'),
    (event_record('resume_started', 'pt_02', index=2, total=3, remaining=2,
                  battery_percent=100.0),
     '[12:34:56]   继续巡检：从 pt_02（第 2/3 个点）开始，剩余 2 个点'),
    (event_record('charging_started', 'charger', battery_percent=35.0, simulated=True),
     '[12:34:56]   开始充电（模拟）：电量 35%'),
    (event_record('charging_progress', 'charger', battery_percent=48.0, simulated=True),
     '[12:34:56]   充电中（模拟）：电量 48%'),
    (event_record('charging_complete', 'charger', battery_percent=100.0, simulated=True),
     '[12:34:56]   充电完成（模拟）：电量 100%'),
    (event_record('run_finished', status='completed_with_skips',
                  counts={'total': 2, 'succeeded': 1, 'skipped': 1}, charging='charged'),
     '[12:34:56] 巡检结束：completed_with_skips（成功 1，跳过 1）'),
    (event_record('run_failed', reason='等待 /navigate_to_pose 超时（30 s）：Nav2 没有起来'),
     '[12:34:56] 巡检中止：等待 /navigate_to_pose 超时（30 s）：Nav2 没有起来'),
    (event_record('run_interrupted', reason='收到停止请求'),
     '[12:34:56] 巡检中止：收到停止请求'),
])
def test_format_event_one_line_per_event(record, expected):
    assert format_event(record) == expected


def test_format_event_unknown_event_falls_back_to_generic_line():
    record = event_record('telemetry', 'pt_01', 1, note='x', speed_mps=0.3)

    # 认识的字段（run_id、时间、事件名、点位、次数）不再重复；其余原样带在行尾
    assert format_event(record) == "[12:34:56] telemetry pt_01 {'note': 'x', 'speed_mps': 0.3}"
    # 没有点位也没有多余字段时，行尾不留空串和花括号
    assert format_event(event_record('heartbeat')) == '[12:34:56] heartbeat'
    assert format_event(event_record('heartbeat', speed_mps=0.3)) == "[12:34:56] heartbeat {'speed_mps': 0.3}"


@pytest.mark.parametrize('charging, expected', [
    ({'status': 'charged', 'battery_percent': 100.0, 'initial_percent': 35.0, 'simulated': True},
     '充电：已回到充电点并充满（模拟充电，35% → 100%）'),
    ({'status': 'not_reached', 'battery_percent': None,
      'reason': '导航没有完成：失败（ABORTED）'},
     '充电：没有回到充电点，未充电（导航没有完成：失败（ABORTED））'),
    ({'status': 'not_reached', 'battery_percent': None},
     '充电：没有回到充电点，未充电（原因未知）'),
    ({'status': 'interrupted'},
     '充电：充电过程被中断'),
    ({'status': 'skipped'},
     '充电：配置里没有充电点，未充电'),
    ({'status': 'not_started', 'battery_percent': None},
     '充电：没有开始'),
    ({},
     '充电：没有开始'),
])
def test_format_charging_line_for_each_status(charging, expected):
    assert format_charging_line(charging) == expected


def test_format_manual_charging_event_and_line():
    record = event_record('charging_manual_required', 'charger',
                          battery_percent=None, simulated=False)
    assert format_event(record) == (
        '[12:34:56]   已回到充电点 charger，等待人工换电/充电（不自动充电）')
    assert format_charging_line({'status': 'manual', 'battery_percent': None}) == (
        '充电：已回到充电点，等待人工换电/充电（未自动充电）')


@pytest.mark.parametrize('recharge, expected', [
    (None, None),
    ({}, None),
    ({'status': 'charged', 'triggered_after': 'machine_nc_left', 'battery_percent': 15.0,
      'threshold_percent': 20.0, 'next_waypoint': 'machine_nw_left',
      'charging': {'status': 'charged', 'battery_percent': 100.0}},
     '中途充电：machine_nc_left 后电量不足（模拟 15% < 20%），已记录进度，'
     '返回充电点充满（15% → 100%），从 machine_nw_left 继续巡检'),
    ({'status': 'not_reached', 'triggered_after': 'machine_nc_left', 'battery_percent': 15.0,
      'threshold_percent': 20.0, 'reason': '导航没有完成：失败（ABORTED）'},
     '中途充电：machine_nc_left 后电量不足（模拟 15% < 20%），已记录进度，'
     '但没有回到充电点，未充电（导航没有完成：失败（ABORTED）），剩余点位未巡检'),
    ({'status': 'interrupted', 'triggered_after': 'machine_nc_left', 'battery_percent': 15.0,
      'threshold_percent': 20.0},
     '中途充电：machine_nc_left 后电量不足（模拟 15% < 20%），已记录进度，'
     '返航充电过程被中断，剩余点位未巡检'),
])
def test_format_recharge_line_for_each_status(recharge, expected):
    assert format_recharge_line(recharge) == expected
