"""体检每一项的判定规则。

纯函数：输入是收到的消息和它们的到达时刻，输出是 CheckResult（通过与否 + 一行实测值）。
收取消息、等超时这些事情在 pre_drive_check.py 里做。

所有机器人相关阈值/话题/frame 都可以通过可选参数 `profile`（RobotProfile）传入；
不传时保持 Go2 仿真的默认值，旧调用和旧测试不受影响。
"""
import math
from dataclasses import dataclass

MIN_CLOCK_RATE_HZ = 5.0
MIN_SCAN_RATE_HZ = 5.0          # 雷达 10 Hz，放宽到一半
MIN_SCAN_VALID_RATIO = 0.3      # 厂房里几乎每个方向都能打到墙，有效点应该接近 100%
MIN_ODOM_RATE_HZ = 10.0         # 里程计 30 Hz
MIN_JOINT_RATE_HZ = 5.0         # 关节状态 30 Hz
EXPECTED_JOINTS = 12
EXPECTED_SCAN_FRAME = 'base_scan'
EXPECTED_ODOM_FRAMES = ('odom', 'base_footprint')
EXPECTED_RESOLUTION = 0.05
MAP_MIN_CELLS = 2               # slam_toolbox 刚激活时发的是 1×1 的占位地图

LIFECYCLE_LABELS = {
    0: 'unknown',
    1: 'unconfigured（没配置）',
    2: 'inactive（配置了但没激活）',
    3: 'active',
    4: 'finalized（已结束）',
}


@dataclass
class CheckResult:
    """一项检查的结果。detail 是给操作者看的一行实测值。"""
    name: str
    ok: bool
    detail: str


def rate_hz(stamps):
    """按到达时刻估算频率（Hz）。消息不足两条、或全都挤在同一时刻，记 0。"""
    if len(stamps) < 2:
        return 0.0
    span = stamps[-1] - stamps[0]
    return (len(stamps) - 1) / span if span > 0 else 0.0


def _rate_text(rate, minimum):
    return f'{rate:.1f} Hz（要求 ≥ {minimum:g}）'


def clock_result(stamps):
    name = '仿真时钟'
    if not stamps:
        return CheckResult(name, False, '没收到 /clock：仿真没起来，或桥接没通')
    rate = rate_hz(stamps)
    return CheckResult(name, rate >= MIN_CLOCK_RATE_HZ, _rate_text(rate, MIN_CLOCK_RATE_HZ))


def scan_result(msg, stamps, profile=None):
    name = '激光雷达'
    if profile is None:
        topic, expected_frame = '/scan', EXPECTED_SCAN_FRAME
        min_rate, min_valid_ratio = MIN_SCAN_RATE_HZ, MIN_SCAN_VALID_RATIO
        expected_points = None
    else:
        topic, expected_frame = profile.topics.scan, profile.frames.scan
        min_rate = profile.sensors.scan_min_rate_hz
        min_valid_ratio = profile.sensors.scan_min_valid_ratio
        expected_points = profile.sensors.scan_expected_points
    if msg is None:
        return CheckResult(name, False, f'没收到 {topic}：雷达或驱动/桥接没通')
    total = len(msg.ranges)
    valid = sum(
        1 for value in msg.ranges
        if math.isfinite(value) and msg.range_min <= value <= msg.range_max)
    ratio = valid / total if total else 0.0
    rate = rate_hz(stamps)
    detail = (f'frame={msg.header.frame_id}，{total} 点，有效 {valid}（{ratio:.0%}），'
              f'{rate:.1f} Hz')
    points_ok = expected_points is None or total == expected_points
    ok = (msg.header.frame_id == expected_frame
          and points_ok
          and ratio >= min_valid_ratio and rate >= min_rate)
    if not ok:
        requirement = (f'要求 frame={expected_frame}、'
                       f'{f"{expected_points} 点、" if expected_points is not None else ""}'
                       f'有效 ≥ {min_valid_ratio:.0%}、≥ {min_rate:g} Hz')
        detail += '；' + requirement
    return CheckResult(name, ok, detail)


def odom_result(frame_id, child_frame_id, stamps, profile=None):
    name = '里程计'
    if profile is None:
        topic, expected_frames, min_rate = '/odom', EXPECTED_ODOM_FRAMES, MIN_ODOM_RATE_HZ
    else:
        topic = profile.topics.odom
        expected_frames = (profile.frames.odom, profile.frames.base)
        min_rate = profile.sensors.odom_min_rate_hz
    if frame_id is None:
        return CheckResult(name, False, f'没收到 {topic}：里程计话题或驱动没通')
    rate = rate_hz(stamps)
    detail = f'{frame_id} → {child_frame_id}，{rate:.1f} Hz'
    ok = ((frame_id, child_frame_id) == expected_frames and rate >= min_rate)
    if not ok:
        detail += f'；要求 {" → ".join(expected_frames)}、≥ {min_rate:g} Hz'
    return CheckResult(name, ok, detail)


def joints_result(joint_count, stamps, profile=None):
    name = '关节状态'
    if profile is None:
        topic, expected = '/joint_states', EXPECTED_JOINTS
        min_rate = MIN_JOINT_RATE_HZ
    else:
        topic = profile.topics.joints
        expected = profile.sensors.joints_expected_count
        min_rate = profile.sensors.joints_min_rate_hz
    if joint_count is None:
        return CheckResult(name, False, f'没收到 {topic}：关节状态发布器或驱动没通')
    rate = rate_hz(stamps)
    detail = f'{joint_count} 个关节，{rate:.1f} Hz'
    count_ok = joint_count > 0 and (expected is None or joint_count == expected)
    ok = count_ok and rate >= min_rate
    if not ok:
        expected_text = f'{expected} 个' if expected is not None else '至少 1 个'
        detail += f'；要求 {expected_text}、≥ {min_rate:g} Hz'
    return CheckResult(name, ok, detail)


def tf_result(can_transform, profile=None):
    name = 'TF'
    if profile is None:
        map_frame, scan_frame = 'map', EXPECTED_SCAN_FRAME
    else:
        map_frame, scan_frame = profile.frames.map, profile.frames.scan
    if can_transform:
        return CheckResult(
            name, True,
            f'{map_frame} → {scan_frame} 可以变换（SLAM、里程计、机器人模型三段 TF 都通）')
    return CheckResult(
        name, False,
        f'{map_frame} → {scan_frame} 变换不了：可能是 SLAM 还没发 {map_frame}→{profile.frames.odom if profile else "odom"}、'
        '里程计 TF 没桥接，或 robot_state_publisher 没收到关节状态')


def map_result(msg, profile=None):
    name = '地图'
    if msg is None:
        return CheckResult(name, False, '没收到 /map：slam_toolbox 还没出图')
    resolution = profile.sensors.map_resolution if profile is not None else EXPECTED_RESOLUTION
    info = msg.info
    detail = (f'{info.width} × {info.height} 格，{info.resolution:g} m/格，'
              f'{info.width * info.resolution:.1f} × {info.height * info.resolution:.1f} m')
    ok = (info.width >= MAP_MIN_CELLS and info.height >= MAP_MIN_CELLS
          and abs(info.resolution - resolution) < 1e-9)
    if not ok:
        detail += f'；要求大于 1×1、{resolution:g} m/格'
    return CheckResult(name, ok, detail)


def slam_result(state_id):
    name = 'SLAM'
    if state_id is None:
        return CheckResult(name, False, '没等到 /slam_toolbox/get_state 的应答：SLAM 节点没起来')
    ok = state_id == 3
    detail = f'/slam_toolbox 状态 {LIFECYCLE_LABELS.get(state_id, state_id)}'
    if not ok:
        detail += '；要求 active（3）'
    return CheckResult(name, ok, detail)


def report(results, elapsed, timeout):
    """把各项结果排成一张表。返回 (是否全部通过, 要打印的行)。"""
    lines = ['---------------- 动车前体检 ----------------']
    lines.extend(
        f'[{"PASS" if result.ok else "FAIL"}] {result.name}：{result.detail}'
        for result in results)
    failed = [result for result in results if not result.ok]
    if failed:
        lines.append(
            f'体检未通过（等了 {timeout:g} s）：{len(failed)} 项没过，先不要动车。'
            '按上面 [FAIL] 行里的提示排查，排障表见 docs/mapping/mapping.md 第 5 节')
    else:
        lines.append(f'体检通过（用时 {elapsed:.1f} s）：{len(results)} 项全部正常，可以动车了')
    return not failed, lines
