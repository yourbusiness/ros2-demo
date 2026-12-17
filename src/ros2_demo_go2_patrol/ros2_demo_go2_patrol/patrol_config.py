"""巡检配置模型与 YAML 校验加载器（不依赖 ROS 运行时）。

配置包含以下顶层字段与小节：
  - frame_id / output_dir：地图坐标系与巡检结果输出目录
  - robot_profile：可选，机器人配置 YAML 路径或名称（见 ros2_demo_robot_profile）
  - waypoints / charging_point：巡检航点列表与可选返航充电点
  - robot：机器人底盘坐标系、相机坐标系、图像话题与里程计话题（可覆盖 profile）
  - retry：导航动作服务器等待超时、单次导航超时与失败重试次数
  - capture：到点停稳阈值、采图超时、模拟光照范围与曝光增益调节参数
  - charging：返航后的充电方式（simulated 模拟 / manual 需人工换电或充电）与时长/初始电量
  - low_battery：可选，中途模拟电量不足的触发点位、电量和阈值（返回充电点充满后继续剩余点位）

同时兼容旧式精简配置（仅 frame_id + waypoints），缺失小节自动采用默认值。
"""

from dataclasses import dataclass, fields
import math
from pathlib import Path
import re

import yaml

from ros2_demo_patrol.patrol_logic import (
    WaypointConfigError,
    yaw_to_quaternion,
)
from ros2_demo_robot_profile.robot_profile import (
    ProfileConfigError,
    resolve_robot_profile,
    workspace_root_from_env,
)

__all__ = [
    'CaptureConfig',
    'ChargingConfig',
    'LowBatteryConfig',
    'PatrolConfig',
    'RetryConfig',
    'RobotConfig',
    'Waypoint',
    'WaypointConfigError',
    'load_patrol_config',
    'yaw_to_quaternion',
]

_NAME_PATTERN = re.compile(r'^[A-Za-z0-9_-]+$')
_CHARGING_MODES = ('simulated', 'manual')


@dataclass(frozen=True)
class Waypoint:
    """一个巡检航点（map 坐标系）。"""

    name: str
    x: float
    y: float
    yaw: float = 0.0
    device: str = ''
    simulated_light_lux: float = 300.0


@dataclass(frozen=True)
class RobotConfig:
    """机器人坐标系与话题配置。"""

    base_frame: str = 'base_footprint'
    camera_frame: str = 'front_camera'
    camera_topic: str = '/front_camera/image_raw'
    odom_topic: str = '/odom'


@dataclass(frozen=True)
class RetryConfig:
    """导航等待、超时与重试参数。"""

    max_retries: int = 1
    server_wait_timeout_s: float = 30.0
    navigation_timeout_s: float = 120.0


@dataclass(frozen=True)
class CaptureConfig:
    """到点稳定判据、采图超时与光照/曝光调整参数。"""

    settle_timeout_s: float = 8.0
    image_timeout_s: float = 5.0
    stable_linear_speed_mps: float = 0.03
    stable_angular_speed_rps: float = 0.05
    illumination_min_lux: float = 100.0
    illumination_max_lux: float = 1200.0
    exposure_gain_min: float = 0.25
    exposure_gain_max: float = 4.0
    exposure_gain_step: float = 0.5


@dataclass(frozen=True)
class ChargingConfig:
    """返航充电参数。mode=simulated 模拟充满；manual 只记录“需人工换电/充电”。"""

    duration_s: float = 10.0
    initial_percent: float = 35.0
    mode: str = 'simulated'


@dataclass(frozen=True)
class LowBatteryConfig:
    """中途模拟电量不足：巡完 after_waypoint 后触发一次，记录进度、返回充电点充满、再继续巡检。"""

    after_waypoint: str
    battery_percent: float
    threshold_percent: float


@dataclass(frozen=True)
class PatrolConfig:
    """一份巡检路线单及任务参数。"""

    frame_id: str
    waypoints: tuple[Waypoint, ...]
    charging_point: Waypoint | None = None
    output_dir: str = 'patrol_results'
    robot_profile: str = ''
    robot: RobotConfig = RobotConfig()
    retry: RetryConfig = RetryConfig()
    capture: CaptureConfig = CaptureConfig()
    charging: ChargingConfig = ChargingConfig()
    low_battery: LowBatteryConfig | None = None


def _require_finite_number(value, label: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise WaypointConfigError(f'{label} 必须是数字')
    number = float(value)
    if not math.isfinite(number):
        raise WaypointConfigError(f'{label} 必须是有限数字')
    return number


def _require_positive_number(value, label: str) -> float:
    number = _require_finite_number(value, label)
    if number <= 0.0:
        raise WaypointConfigError(f'{label} 必须大于 0')
    return number


def _require_non_negative_number(value, label: str) -> float:
    number = _require_finite_number(value, label)
    if number < 0.0:
        raise WaypointConfigError(f'{label} 不能是负数')
    return number


def _require_non_empty_str(value, label: str) -> str:
    if not isinstance(value, str) or not value.strip():
        raise WaypointConfigError(f'{label} 必须是非空字符串')
    return value.strip()


def _require_non_negative_int(value, label: str) -> int:
    if isinstance(value, bool) or not isinstance(value, int):
        raise WaypointConfigError(f'{label} 必须是整数')
    if value < 0:
        raise WaypointConfigError(f'{label} 不能是负数')
    return value


def _require_percent(value, label: str) -> float:
    number = _require_finite_number(value, label)
    if not (0.0 <= number <= 100.0):
        raise WaypointConfigError(f'{label} 必须在 0 到 100 之间')
    return number


def _require_charging_mode(value, label: str) -> str:
    text = _require_non_empty_str(value, label)
    if text not in _CHARGING_MODES:
        raise WaypointConfigError(f'{label} 必须是 simulated 或 manual')
    return text


def _require_mapping_with_keys(
        value, label: str, allowed_keys: frozenset[str]) -> dict:
    if not isinstance(value, dict):
        raise WaypointConfigError(f'{label} 必须是映射')
    unknown = sorted(str(k) for k in set(value) - allowed_keys)
    if unknown:
        raise WaypointConfigError(
            f'{label} 包含未知字段: {", ".join(unknown)}')
    return value


_WAYPOINT_KEYS = frozenset(f.name for f in fields(Waypoint))
_TOP_LEVEL_KEYS = frozenset(f.name for f in fields(PatrolConfig))

_SECTION_RULES = {
    'robot': (
        RobotConfig,
        {
            'base_frame': _require_non_empty_str,
            'camera_frame': _require_non_empty_str,
            'camera_topic': _require_non_empty_str,
            'odom_topic': _require_non_empty_str,
        },
    ),
    'retry': (
        RetryConfig,
        {
            'max_retries': _require_non_negative_int,
            'server_wait_timeout_s': _require_positive_number,
            'navigation_timeout_s': _require_positive_number,
        },
    ),
    'capture': (
        CaptureConfig,
        {
            'settle_timeout_s': _require_positive_number,
            'image_timeout_s': _require_positive_number,
            'stable_linear_speed_mps': _require_non_negative_number,
            'stable_angular_speed_rps': _require_non_negative_number,
            'illumination_min_lux': _require_non_negative_number,
            'illumination_max_lux': _require_finite_number,
            'exposure_gain_min': _require_positive_number,
            'exposure_gain_max': _require_positive_number,
            'exposure_gain_step': _require_positive_number,
        },
    ),
    'charging': (
        ChargingConfig,
        {
            'duration_s': _require_positive_number,
            'initial_percent': _require_percent,
            'mode': _require_charging_mode,
        },
    ),
}


def _parse_section(raw: dict, name: str, rules, defaults=None):
    dataclass_type, validators = rules
    if defaults is None:
        defaults = dataclass_type()
    if name not in raw:
        return defaults
    allowed_keys = frozenset(f.name for f in fields(dataclass_type))
    section = _require_mapping_with_keys(raw[name], name, allowed_keys)
    parsed = {
        field_name: validator(
            section.get(field_name, getattr(defaults, field_name)),
            f'{name}.{field_name}',
        )
        for field_name, validator in validators.items()
    }
    return dataclass_type(**parsed)


def _validate_capture(capture: CaptureConfig) -> CaptureConfig:
    if capture.illumination_min_lux >= capture.illumination_max_lux:
        raise WaypointConfigError(
            'capture.illumination_min_lux 必须小于 capture.illumination_max_lux')
    if capture.exposure_gain_min > capture.exposure_gain_max:
        raise WaypointConfigError(
            'capture.exposure_gain_min 不能大于 capture.exposure_gain_max')
    return capture


def _parse_waypoint(item, label: str, seen_names: set[str]) -> Waypoint:
    item = _require_mapping_with_keys(item, label, _WAYPOINT_KEYS)

    raw_name = item.get('name')
    if not isinstance(raw_name, str) or not raw_name.strip():
        raise WaypointConfigError(f'{label} 缺少非空 name')
    name = raw_name.strip()
    if not _NAME_PATTERN.fullmatch(name):
        raise WaypointConfigError(
            f'{label} 的 name ({name}) 只能包含字母、数字、下划线和短横线')
    if name in seen_names:
        raise WaypointConfigError(f'航点名称重复: {name}')
    seen_names.add(name)

    x = _require_finite_number(item.get('x'), f'{label} ({name}) 的 x')
    y = _require_finite_number(item.get('y'), f'{label} ({name}) 的 y')
    yaw = _require_finite_number(
        item.get('yaw', 0.0), f'{label} ({name}) 的 yaw')

    raw_device = item.get('device', '')
    if not isinstance(raw_device, str):
        raise WaypointConfigError(f'{label} ({name}) 的 device 必须是字符串')
    device = raw_device.strip()

    simulated_light_lux = _require_positive_number(
        item.get('simulated_light_lux', 300.0),
        f'{label} ({name}) 的 simulated_light_lux',
    )
    return Waypoint(
        name=name,
        x=x,
        y=y,
        yaw=yaw,
        device=device,
        simulated_light_lux=simulated_light_lux,
    )


def _parse_low_battery(raw: dict, waypoints, charging_point, charging: ChargingConfig):
    if 'low_battery' not in raw:
        return None
    label = 'low_battery'
    section = _require_mapping_with_keys(
        raw['low_battery'], label, frozenset(f.name for f in fields(LowBatteryConfig)))
    after_waypoint = _require_non_empty_str(
        section.get('after_waypoint'), f'{label}.after_waypoint')
    names = [waypoint.name for waypoint in waypoints]
    if after_waypoint not in names:
        raise WaypointConfigError(
            f'{label}.after_waypoint ({after_waypoint}) 不在 waypoints 里')
    if after_waypoint == names[-1]:
        raise WaypointConfigError(
            f'{label}.after_waypoint 不能是最后一个航点：充电后没有剩余点位')
    battery_percent = _require_percent(
        section.get('battery_percent'), f'{label}.battery_percent')
    threshold_percent = _require_percent(
        section.get('threshold_percent'), f'{label}.threshold_percent')
    if battery_percent >= threshold_percent:
        raise WaypointConfigError(
            f'{label}.battery_percent 必须小于 {label}.threshold_percent')
    if charging_point is None:
        raise WaypointConfigError(
            f'配置了 {label} 但没有 charging_point：无法返回充电点充电')
    if charging.mode != 'simulated':
        raise WaypointConfigError(
            f'{label} 需要模拟充电模式：charging.mode 必须是 simulated')
    return LowBatteryConfig(
        after_waypoint=after_waypoint,
        battery_percent=battery_percent,
        threshold_percent=threshold_percent,
    )


def _resolve_profile(raw: dict):
    raw_profile = raw.get('robot_profile', '')
    if not isinstance(raw_profile, str):
        raise WaypointConfigError('robot_profile 必须是字符串')
    ref = raw_profile.strip()
    if not ref:
        return ''
    try:
        return ref, resolve_robot_profile(ref, workspace_root_from_env())
    except ProfileConfigError as exc:
        raise WaypointConfigError(f'robot_profile 读取失败：{exc}') from exc


def load_patrol_config(path) -> PatrolConfig:
    """读取并校验巡检配置 YAML。任何不合法都会抛 WaypointConfigError。"""
    config_path = Path(path).expanduser()
    if not config_path.is_file():
        raise WaypointConfigError(f'航点文件不存在: {config_path}')

    try:
        with config_path.open('r', encoding='utf-8') as stream:
            raw = yaml.safe_load(stream)
    except yaml.YAMLError as exc:
        raise WaypointConfigError(f'航点文件 YAML 解析失败: {exc}') from exc

    if not isinstance(raw, dict):
        raise WaypointConfigError(
            '航点文件顶层必须是映射，并且包含 waypoints 键')
    _require_mapping_with_keys(raw, '航点文件顶层', _TOP_LEVEL_KEYS)

    frame_id = _require_non_empty_str(raw.get('frame_id', 'map'), 'frame_id')
    output_dir = _require_non_empty_str(
        raw.get('output_dir', 'patrol_results'), 'output_dir')

    raw_waypoints = raw.get('waypoints')
    if not isinstance(raw_waypoints, list) or not raw_waypoints:
        raise WaypointConfigError('waypoints 必须是非空列表')

    seen_names: set[str] = set()
    waypoints = tuple(
        _parse_waypoint(item, f'第 {index + 1} 个航点', seen_names)
        for index, item in enumerate(raw_waypoints)
    )
    charging_point = (
        _parse_waypoint(raw['charging_point'], 'charging_point', seen_names)
        if 'charging_point' in raw
        else None
    )

    resolved = _resolve_profile(raw)
    if resolved:
        robot_profile_ref, profile = resolved
        robot_defaults = RobotConfig(
            base_frame=profile.frames.base,
            camera_frame=profile.frames.camera,
            camera_topic=profile.topics.camera,
            odom_topic=profile.topics.odom,
        )
        charging_defaults = ChargingConfig(mode=profile.charging_mode)
    else:
        robot_profile_ref = ''
        robot_defaults = RobotConfig()
        charging_defaults = ChargingConfig()

    robot = _parse_section(raw, 'robot', _SECTION_RULES['robot'], robot_defaults)
    retry = _parse_section(raw, 'retry', _SECTION_RULES['retry'])
    capture = _validate_capture(
        _parse_section(raw, 'capture', _SECTION_RULES['capture']),
    )
    charging = _parse_section(
        raw, 'charging', _SECTION_RULES['charging'], charging_defaults)
    low_battery = _parse_low_battery(raw, waypoints, charging_point, charging)

    return PatrolConfig(
        frame_id=frame_id,
        waypoints=waypoints,
        charging_point=charging_point,
        output_dir=output_dir,
        robot_profile=robot_profile_ref,
        robot=robot,
        retry=retry,
        capture=capture,
        charging=charging,
        low_battery=low_battery,
    )
