"""巡检事件、明确标注为模拟的测量数据、以及一次巡检的总结文件。不依赖 ROS。"""
from datetime import datetime
import json
import math
from pathlib import Path
import random

SIMULATED_MEASUREMENT_RANGES = {
    'temperature_c': (30.0, 55.0),
    'vibration_mm_s': (1.0, 5.0),
    'pressure_mpa': (0.45, 0.65),
}

# 巡检事件话题：客户端发 std_msgs/String，内容是一条事件的 JSON；监控节点只读
EVENT_TOPIC = '/patrol/event'


def wall_time() -> str:
    return datetime.now().astimezone().isoformat(timespec='seconds')


def wall_clock() -> str:
    """当前时刻的 HH:MM:SS。"""
    return datetime.now().strftime('%H:%M:%S')


def new_run_id() -> str:
    return datetime.now().strftime('%Y%m%d_%H%M%S_%f')


def yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    """平面朝向角（弧度）。"""
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def simulated_measurements(run_id: str, point_name: str) -> dict:
    """同一轮、同一个点位的模拟读数固定不变；simulated=True 说明它不是真实传感器数据。"""
    rng = random.Random(f'{run_id}:{point_name}')
    readings = {key: round(rng.uniform(low, high), ndigits)
                for key, (low, high), ndigits in (
                    ('temperature_c', SIMULATED_MEASUREMENT_RANGES['temperature_c'], 2),
                    ('vibration_mm_s', SIMULATED_MEASUREMENT_RANGES['vibration_mm_s'], 3),
                    ('pressure_mpa', SIMULATED_MEASUREMENT_RANGES['pressure_mpa'], 3))}
    return {'simulated': True, **readings}


def format_point_line(result: dict) -> str:
    """总结里一行一个点位，给人看的。"""
    name = result['name']
    if result['status'] == 'succeeded':
        pose = result['actual_pose']
        orientation = pose['orientation']
        yaw = math.degrees(yaw_from_quaternion(
            orientation['x'], orientation['y'], orientation['z'], orientation['w']))
        line = (f'  {name}  成功  位姿 x={pose["x"]:.2f} y={pose["y"]:.2f} '
                f'朝向 {yaw:.1f}°  照片 {result["photo"]}')
        adjustments = result.get('condition_adjustments') or []
        if adjustments:
            line += f'（曝光 ×{result["exposure_gain"]:g}：{adjustments[0]}）'
        return line
    return f'  {name}  跳过  原因：{result.get("reason")}'


class RunReporter:
    """一次巡检的落盘：records.jsonl 逐条追加，summary.json 最后写一次。"""

    def __init__(self, output_root, run_id: str):
        self.run_id = run_id
        self.run_dir = Path(output_root) / run_id
        self.run_dir.mkdir(parents=True, exist_ok=False)   # 同名目录已存在就报错，不覆盖旧结果
        (self.run_dir / 'images').mkdir()
        self.records_path = self.run_dir / 'records.jsonl'
        self.summary_path = self.run_dir / 'summary.json'
        self.progress_path = self.run_dir / 'progress.json'
        self.started_at = wall_time()
        self.point_results = []

    def emit(self, event: str, point=None, attempt: int = 0, **fields) -> dict:
        record = {'run_id': self.run_id, 'timestamp': wall_time(), 'event': event,
                  'point': point, 'attempt': attempt, **fields}
        with self.records_path.open('a', encoding='utf-8') as stream:
            stream.write(json.dumps(record, ensure_ascii=False) + '\n')
        return record

    def add_point_result(self, result: dict) -> None:
        self.point_results.append(result)

    def counts(self) -> dict:
        succeeded = sum(1 for r in self.point_results if r['status'] == 'succeeded')
        return {'total': len(self.point_results), 'succeeded': succeeded,
                'skipped': len(self.point_results) - succeeded}

    def write_progress(self, progress: dict) -> Path:
        """中途电量不足时的进度检查点：先写临时文件再原子替换。"""
        temporary = self.progress_path.with_name(self.progress_path.name + '.tmp')
        try:
            temporary.write_text(
                json.dumps(progress, ensure_ascii=False, indent=2) + '\n',
                encoding='utf-8',
            )
            temporary.replace(self.progress_path)
        finally:
            if temporary.exists():
                temporary.unlink()
        return self.progress_path

    def finish(self, status: str, charging: dict, recharge: dict | None = None) -> dict:
        summary = {'run_id': self.run_id, 'status': status,
                   'started_at': self.started_at, 'finished_at': wall_time(),
                   'counts': self.counts(), 'points': self.point_results,
                   'charging': charging, 'recharge': recharge}
        temporary = self.summary_path.with_name(self.summary_path.name + '.tmp')
        try:
            temporary.write_text(
                json.dumps(summary, ensure_ascii=False, indent=2) + '\n',
                encoding='utf-8',
            )
            temporary.replace(self.summary_path)
        finally:
            if temporary.exists():
                temporary.unlink()
        return summary


def _clock(stamp: str) -> str:
    """从 ISO 时间里取出 HH:MM:SS。"""
    return stamp[11:19] if len(stamp) >= 19 else stamp


def format_event(record: dict) -> str:
    """一条巡检事件一行，给终端看的。客户端日志和监控节点共用。"""
    event, point = record['event'], record.get('point') or ''
    attempt = record.get('attempt') or 0
    prefix = f'[{_clock(record.get("timestamp", ""))}] '

    def line(text: str) -> str:
        return prefix + text

    if event == 'run_started':
        return line(f"开始巡检：{record['total']} 个点位，充电点 {record['charging_point']}")
    if event == 'point_started':
        return line(f"前往第 {record['index']}/{record['total']} 个巡检点 {point}"
                    f"（{record.get('device') or '未标注设备'}）")
    if event == 'navigation_started':
        target = record['target']
        return line(f"  导航（第 {attempt} 次）→ x={target['x']:.2f} y={target['y']:.2f} "
                    f"朝向 {math.degrees(target['yaw']):.0f}°")
    if event == 'navigation_succeeded':
        return line(f'  到点（第 {attempt} 次，用时 {record["elapsed_s"]} s）')
    if event == 'navigation_failed':
        return line(f'  导航没成功（第 {attempt} 次，用时 {record["elapsed_s"]} s）：{record["reason"]}')
    if event == 'condition_failed':
        return line(f'  巡检条件不满足（第 {attempt} 次）：{record["reason"]}')
    if event == 'condition_adjusted':
        return line(f"  调整曝光增益：{record['previous_gain']:g} → {record['exposure_gain']:g}，重试")
    if event == 'capture_failed':
        return line(f'  拍照存档失败（第 {attempt} 次）：{record["reason"]}')
    if event == 'photo_saved':
        pose = record['pose']
        return line(f"  已拍照：{record['photo']}（曝光 ×{record['exposure_gain']:g}，"
                    f"位姿 x={pose['x']:.2f} y={pose['y']:.2f}）")
    if event == 'point_skipped':
        return line(f'  跳过 {point}：{record["reason"]}')
    if event == 'battery_low':
        return line(f"  电量不足（模拟）：{record['battery_percent']:g}% < "
                    f"{record['threshold_percent']:g}%，先记录进度再返回充电")
    if event == 'progress_saved':
        return line(f"  已记录巡检进度：已完成 {record['completed']}/{record['total']}，"
                    f"剩余 {record['remaining']} 个点，下一个 {record['next_waypoint']}"
                    f"（{record['file']}）")
    if event == 'recharge_started':
        return line(f'  中途返航充电：返回充电点 {point}')
    if event == 'recharge_succeeded':
        return line(f'  已回到充电点 {point}')
    if event == 'recharge_failed':
        return line(f'  没有回到充电点 {point}：{record["reason"]}')
    if event == 'resume_started':
        return line(f"  继续巡检：从 {point}（第 {record['index']}/{record['total']} 个点）"
                    f"开始，剩余 {record['remaining']} 个点")
    if event == 'return_started':
        return line(f'返回充电点 {point}')
    if event == 'return_succeeded':
        return line(f'  已回到充电点 {point}')
    if event == 'return_failed':
        return line(f'  没有回到充电点 {point}：{record["reason"]}')
    if event == 'charging_started':
        return line(f"  开始充电（模拟）：电量 {record['battery_percent']:g}%")
    if event == 'charging_progress':
        return line(f"  充电中（模拟）：电量 {record['battery_percent']:g}%")
    if event == 'charging_complete':
        return line(f"  充电完成（模拟）：电量 {record['battery_percent']:g}%")
    if event == 'charging_manual_required':
        return line(f'  已回到充电点 {point}，等待人工换电/充电（不自动充电）')
    if event == 'run_finished':
        counts = record['counts']
        return line(f"巡检结束：{record['status']}（成功 {counts['succeeded']}，跳过 {counts['skipped']}）")
    if event in ('run_failed', 'run_interrupted'):
        return line(f'巡检中止：{record.get("reason", "")}')
    rest = {key: value for key, value in record.items()
            if key not in ('run_id', 'timestamp', 'event', 'point', 'attempt')}
    return line(' '.join(part for part in (event, point, str(rest) if rest else '') if part))


def format_charging_line(charging: dict) -> str:
    """总结里的一行充电结果。"""
    status = charging.get('status')
    if status == 'charged':
        return (f"充电：已回到充电点并充满（模拟充电，{charging.get('initial_percent', 0):g}% → "
                f"{charging['battery_percent']:g}%）")
    if status == 'manual':
        return '充电：已回到充电点，等待人工换电/充电（未自动充电）'
    if status == 'not_reached':
        return f"充电：没有回到充电点，未充电（{charging.get('reason', '原因未知')}）"
    if status == 'interrupted':
        return '充电：充电过程被中断'
    if status == 'skipped':
        return '充电：配置里没有充电点，未充电'
    return '充电：没有开始'


def format_recharge_line(recharge: dict | None) -> str | None:
    """总结里的一行中途充电结果；没有触发过中途充电时返回 None。"""
    if not recharge:
        return None
    after = recharge['triggered_after']
    battery = recharge['battery_percent']
    threshold = recharge['threshold_percent']
    prefix = (f"中途充电：{after} 后电量不足（模拟 {battery:g}% < {threshold:g}%），"
              f"已记录进度，")
    status = recharge.get('status')
    if status == 'charged':
        final = recharge['charging']['battery_percent']
        return (f"{prefix}返回充电点充满（{battery:g}% → {final:g}%），"
                f"从 {recharge.get('next_waypoint')} 继续巡检")
    if status == 'not_reached':
        return (f"{prefix}但没有回到充电点，未充电（{recharge.get('reason', '原因未知')}），"
                f"剩余点位未巡检")
    if status == 'interrupted':
        return f"{prefix}返航充电过程被中断，剩余点位未巡检"
    return f"{prefix}状态 {status}"
