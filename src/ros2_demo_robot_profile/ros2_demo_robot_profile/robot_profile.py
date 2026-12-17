"""单个机器人（或仿真机器人）的配置模型与 YAML 加载器（不依赖 ROS 运行时）。

机器人之间的差异集中在这里：坐标系、话题名、体检阈值、雷达/相机规格、运动上限、
Nav2 生命周期节点清单和充电能力。流程代码和 launch 只读这份配置，不再写死 Go2 的名字。
"""

from dataclasses import dataclass, field, fields
import math
import os
from pathlib import Path

import yaml

__all__ = [
    'DEFAULT_NAV2_LIFECYCLE_NODES',
    'Frames',
    'LidarConfig',
    'MotionConfig',
    'Nav2Config',
    'ProfileConfigError',
    'RobotProfile',
    'Sensors',
    'Topics',
    'load_robot_profile',
    'resolve_robot_profile',
    'workspace_root_from_env',
]

# nav2_bringup 在 Jazzy 上由 localization、navigation 两个生命周期管理器管的节点
DEFAULT_NAV2_LIFECYCLE_NODES = (
    'map_server', 'amcl', 'controller_server', 'smoother_server', 'planner_server',
    'route_server', 'behavior_server', 'velocity_smoother', 'collision_monitor',
    'bt_navigator', 'waypoint_follower', 'docking_server',
)


class ProfileConfigError(ValueError):
    """机器人配置缺失或内容不合法时抛出。"""


@dataclass(frozen=True)
class Frames:
    map: str = 'map'
    odom: str = 'odom'
    base: str = 'base_footprint'
    scan: str = 'base_scan'
    camera: str = 'front_camera'


@dataclass(frozen=True)
class Topics:
    scan: str = '/scan'
    odom: str = '/odom'
    joints: str = '/joint_states'
    camera: str = '/front_camera/image_raw'
    clock: str = '/clock'
    cmd_vel: str = '/cmd_vel'
    battery: str = ''          # 实机预留：BatteryState 话题；空 = 未知/不支持


@dataclass(frozen=True)
class Sensors:
    require_clock: bool = True
    scan_min_rate_hz: float = 5.0
    scan_min_valid_ratio: float = 0.3
    scan_expected_points: int | None = 360
    odom_min_rate_hz: float = 10.0
    joints_min_rate_hz: float = 5.0
    joints_expected_count: int | None = 12
    camera_min_rate_hz: float = 1.0
    camera_encoding: str = 'rgb8'
    map_resolution: float = 0.05


@dataclass(frozen=True)
class LidarConfig:
    range_min: float = 0.15
    range_max: float = 25.0


@dataclass(frozen=True)
class MotionConfig:
    robot_radius: float = 0.35
    max_linear_speed_mps: float = 0.5
    max_angular_speed_rps: float = 1.9


@dataclass(frozen=True)
class Nav2Config:
    lifecycle_nodes: tuple[str, ...] = DEFAULT_NAV2_LIFECYCLE_NODES


@dataclass(frozen=True)
class RobotProfile:
    """一份机器人配置。mode=sim 时依赖 /clock；mode=real 时使用系统时钟。"""

    name: str
    mode: str
    frames: Frames = field(default_factory=Frames)
    topics: Topics = field(default_factory=Topics)
    sensors: Sensors = field(default_factory=Sensors)
    lidar: LidarConfig = field(default_factory=LidarConfig)
    motion: MotionConfig = field(default_factory=MotionConfig)
    nav2: Nav2Config = field(default_factory=Nav2Config)
    charging_mode: str = 'simulated'

    @property
    def use_sim_time(self) -> bool:
        return self.mode == 'sim'


def _require_mapping(value, label: str, allowed_keys) -> dict:
    if not isinstance(value, dict):
        raise ProfileConfigError(f'{label} 必须是映射')
    unknown = sorted(str(key) for key in set(value) - set(allowed_keys))
    if unknown:
        raise ProfileConfigError(f'{label} 包含未知字段: {", ".join(unknown)}')
    return value


def _require_non_empty_str(value, label: str) -> str:
    if not isinstance(value, str) or not value.strip():
        raise ProfileConfigError(f'{label} 必须是非空字符串')
    return value.strip()


def _require_str(value, label: str) -> str:
    if not isinstance(value, str):
        raise ProfileConfigError(f'{label} 必须是字符串')
    return value.strip()


def _require_bool(value, label: str) -> bool:
    if not isinstance(value, bool):
        raise ProfileConfigError(f'{label} 必须是 true 或 false')
    return value


def _require_number(value, label: str, minimum: float | None = None,
                    strictly_positive: bool = False) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ProfileConfigError(f'{label} 必须是数字')
    number = float(value)
    if not math.isfinite(number):
        raise ProfileConfigError(f'{label} 必须是有限数字')
    if strictly_positive and number <= 0.0:
        raise ProfileConfigError(f'{label} 必须大于 0')
    if minimum is not None and number < minimum:
        raise ProfileConfigError(f'{label} 不能小于 {minimum:g}')
    return number


def _require_optional_positive_int(value, label: str) -> int | None:
    if value is None:
        return None
    if isinstance(value, bool) or not isinstance(value, int) or value <= 0:
        raise ProfileConfigError(f'{label} 必须是正整数或 null')
    return value


def _require_ratio(value, label: str) -> float:
    number = _require_number(value, label)
    if not (0.0 <= number <= 1.0):
        raise ProfileConfigError(f'{label} 必须在 0 到 1 之间')
    return number


def _parse_section(raw: dict, name: str, dataclass_type, validators: dict):
    defaults = dataclass_type()
    if name not in raw:
        return defaults
    allowed = [item.name for item in fields(dataclass_type)]
    section = _require_mapping(raw[name], name, allowed)
    parsed = {}
    for field_name, validator in validators.items():
        parsed[field_name] = validator(
            section.get(field_name, getattr(defaults, field_name)),
            f'{name}.{field_name}',
        )
    return dataclass_type(**parsed)


_FRAMES_RULES = {
    name: _require_non_empty_str
    for name in ('map', 'odom', 'base', 'scan', 'camera')
}
_TOPICS_RULES = {
    name: (_require_str if name == 'battery' else _require_non_empty_str)
    for name in ('scan', 'odom', 'joints', 'camera', 'clock', 'cmd_vel', 'battery')
}
_SENSORS_RULES = {
    'require_clock': _require_bool,
    'scan_min_rate_hz': lambda value, label: _require_number(value, label, strictly_positive=True),
    'scan_min_valid_ratio': _require_ratio,
    'scan_expected_points': _require_optional_positive_int,
    'odom_min_rate_hz': lambda value, label: _require_number(value, label, strictly_positive=True),
    'joints_min_rate_hz': lambda value, label: _require_number(value, label, strictly_positive=True),
    'joints_expected_count': _require_optional_positive_int,
    'camera_min_rate_hz': lambda value, label: _require_number(value, label, strictly_positive=True),
    'camera_encoding': _require_str,
    'map_resolution': lambda value, label: _require_number(value, label, strictly_positive=True),
}
_LIDAR_RULES = {
    'range_min': lambda value, label: _require_number(value, label, minimum=0.0),
    'range_max': lambda value, label: _require_number(value, label, strictly_positive=True),
}
_MOTION_RULES = {
    'robot_radius': lambda value, label: _require_number(value, label, strictly_positive=True),
    'max_linear_speed_mps': lambda value, label: _require_number(value, label, strictly_positive=True),
    'max_angular_speed_rps': lambda value, label: _require_number(value, label, strictly_positive=True),
}
_TOP_LEVEL_KEYS = frozenset(item.name for item in fields(RobotProfile))


def _parse_nav2(raw: dict) -> Nav2Config:
    defaults = Nav2Config()
    if 'nav2' not in raw:
        return defaults
    allowed = [item.name for item in fields(Nav2Config)]
    section = _require_mapping(raw['nav2'], 'nav2', allowed)
    raw_nodes = section.get('lifecycle_nodes', defaults.lifecycle_nodes)
    if not isinstance(raw_nodes, (list, tuple)) or not raw_nodes:
        raise ProfileConfigError('nav2.lifecycle_nodes 必须是非空列表')
    nodes = tuple(_require_non_empty_str(node, 'nav2.lifecycle_nodes') for node in raw_nodes)
    if len(set(nodes)) != len(nodes):
        raise ProfileConfigError('nav2.lifecycle_nodes 不能有重复项')
    return Nav2Config(lifecycle_nodes=nodes)


def _validate(profile: RobotProfile) -> RobotProfile:
    if profile.mode not in ('sim', 'real'):
        raise ProfileConfigError(f'mode 必须是 sim 或 real，现在是 {profile.mode!r}')
    if profile.charging_mode not in ('simulated', 'manual'):
        raise ProfileConfigError(
            f'charging_mode 必须是 simulated 或 manual，现在是 {profile.charging_mode!r}')
    if profile.lidar.range_min >= profile.lidar.range_max:
        raise ProfileConfigError('lidar.range_min 必须小于 lidar.range_max')
    if profile.sensors.camera_min_rate_hz <= 0:
        raise ProfileConfigError('sensors.camera_min_rate_hz 必须大于 0')
    return profile


def load_robot_profile(path) -> RobotProfile:
    """读取并校验机器人配置 YAML。不合法时抛 ProfileConfigError。"""
    config_path = Path(path).expanduser()
    if not config_path.is_file():
        raise ProfileConfigError(f'机器人配置文件不存在: {config_path}')
    try:
        with config_path.open('r', encoding='utf-8') as stream:
            raw = yaml.safe_load(stream)
    except yaml.YAMLError as exc:
        raise ProfileConfigError(f'机器人配置 YAML 解析失败: {exc}') from exc
    if not isinstance(raw, dict):
        raise ProfileConfigError('机器人配置顶层必须是映射')
    _require_mapping(raw, '机器人配置顶层', _TOP_LEVEL_KEYS)

    frames = _parse_section(raw, 'frames', Frames, _FRAMES_RULES)
    topics = _parse_section(raw, 'topics', Topics, _TOPICS_RULES)
    sensors = _parse_section(raw, 'sensors', Sensors, _SENSORS_RULES)
    lidar = _parse_section(raw, 'lidar', LidarConfig, _LIDAR_RULES)
    motion = _parse_section(raw, 'motion', MotionConfig, _MOTION_RULES)
    nav2 = _parse_nav2(raw)

    profile = RobotProfile(
        name=_require_non_empty_str(raw.get('name'), 'name'),
        mode=_require_non_empty_str(raw.get('mode'), 'mode'),
        frames=frames,
        topics=topics,
        sensors=sensors,
        lidar=lidar,
        motion=motion,
        nav2=nav2,
        charging_mode=_require_non_empty_str(raw.get('charging_mode', 'simulated'), 'charging_mode'),
    )
    return _validate(profile)


def _shared_config_dir() -> list[Path]:
    """优先安装后的 share/config，其次源码包里的 config（单测可直接跑）。"""
    directories = []
    try:
        from ament_index_python.packages import get_package_share_directory
        directories.append(Path(get_package_share_directory('ros2_demo_robot_profile')) / 'config')
    except Exception:  # noqa: BLE001 - 没 source ROS 环境时退回源码目录
        pass
    directories.append(Path(__file__).resolve().parents[1] / 'config')
    return directories


def workspace_root_from_env() -> Path:
    for key in ('ROS2_DEMO_WS_ROOT', 'GO2_PATROL_WS_ROOT', 'GO2_MAPPING_WS_ROOT'):
        value = os.environ.get(key)
        if value:
            return Path(value)
    return Path.cwd()


def resolve_robot_profile(ref: str, workspace_root=None) -> RobotProfile:
    """按路径、相对工作空间路径或配置名（如 go2_sim）加载机器人配置。"""
    if not isinstance(ref, str) or not ref.strip():
        raise ProfileConfigError('robot_profile 必须是非空字符串')
    text = ref.strip()
    path = Path(text).expanduser()
    candidates = []
    if path.is_absolute():
        candidates.append(path)
    else:
        candidates.append(path)
        if workspace_root is not None:
            candidates.append(Path(workspace_root) / path)
    if path.suffix == '':
        for directory in _shared_config_dir():
            candidates.append(directory / f'{text}.yaml')
    for candidate in candidates:
        if candidate.is_file():
            return load_robot_profile(candidate)
    tried = ', '.join(str(candidate) for candidate in candidates)
    raise ProfileConfigError(f'找不到机器人配置 {ref!r}（尝试过：{tried}）')
