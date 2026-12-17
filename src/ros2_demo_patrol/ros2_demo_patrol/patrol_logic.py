"""巡检的纯业务逻辑：读航点、yaw 转四元数、失败重试状态机。

这个模块**不 import 任何 ROS 包**，所以可以脱离 Nav2 / Gazebo 单独测试。
"""

from dataclasses import dataclass
import math
from pathlib import Path

import yaml


class WaypointConfigError(ValueError):
    """航点文件缺失或内容不合法时抛出。"""


@dataclass(frozen=True)
class Waypoint:
    """一个巡检航点（map 坐标系）。"""

    name: str
    x: float
    y: float
    yaw: float = 0.0


@dataclass(frozen=True)
class PatrolConfig:
    """一份巡检路线单。"""

    frame_id: str
    waypoints: tuple[Waypoint, ...]


def yaw_to_quaternion(yaw: float) -> tuple[float, float, float, float]:
    """把平面朝向角（弧度）转成四元数 (x, y, z, w)。

    只绕 z 轴旋转，所以 x = y = 0。
    """
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


def _require_finite_number(value, label: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise WaypointConfigError(f'{label} 必须是数字')
    number = float(value)
    if not math.isfinite(number):
        raise WaypointConfigError(f'{label} 必须是有限数字')
    return number


def _parse_waypoint(item, index: int, seen_names: set[str]) -> Waypoint:
    label = f'第 {index + 1} 个航点'
    if not isinstance(item, dict):
        raise WaypointConfigError(f'{label} 必须是映射（name/x/y）')

    raw_name = item.get('name')
    if not isinstance(raw_name, str) or not raw_name.strip():
        raise WaypointConfigError(f'{label} 缺少非空 name')
    name = raw_name.strip()
    if name in seen_names:
        raise WaypointConfigError(f'航点名称重复: {name}')
    seen_names.add(name)

    x = _require_finite_number(item.get('x'), f'{label} ({name}) 的 x')
    y = _require_finite_number(item.get('y'), f'{label} ({name}) 的 y')
    yaw = _require_finite_number(
        item.get('yaw', 0.0), f'{label} ({name}) 的 yaw')
    return Waypoint(name=name, x=x, y=y, yaw=yaw)


def load_patrol_config(path) -> PatrolConfig:
    """读取并校验航点 YAML。任何不合法都会抛 WaypointConfigError。"""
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

    frame_id = raw.get('frame_id', 'map')
    if not isinstance(frame_id, str) or not frame_id.strip():
        raise WaypointConfigError('frame_id 必须是非空字符串')

    raw_waypoints = raw.get('waypoints')
    if not isinstance(raw_waypoints, list) or not raw_waypoints:
        raise WaypointConfigError('waypoints 必须是非空列表')

    seen_names: set[str] = set()
    waypoints = tuple(
        _parse_waypoint(item, index, seen_names)
        for index, item in enumerate(raw_waypoints)
    )
    return PatrolConfig(frame_id=frame_id.strip(), waypoints=waypoints)


class PatrolStateMachine:
    """决定“成功/失败之后干什么”。

    on_result() 的返回值：
      NEXT  —— 当前点已完成，去下一个点
      RETRY —— 当前点失败，重试同一个点
      SKIP  —— 当前点重试次数用完，跳过，去下一个点
      DONE  —— 已经没有下一个点了
    """

    NEXT = 'next'
    RETRY = 'retry'
    SKIP = 'skip'
    DONE = 'done'

    def __init__(self, waypoints, max_retries: int = 1) -> None:
        if isinstance(max_retries, bool) or not isinstance(max_retries, int):
            raise ValueError('max_retries 必须是整数')
        if max_retries < 0:
            raise ValueError('max_retries 不能是负数')
        self._waypoints = tuple(waypoints)
        self._max_retries = max_retries
        self._index = 0
        self._attempts = 0

    @property
    def current(self) -> Waypoint | None:
        if self._index >= len(self._waypoints):
            return None
        return self._waypoints[self._index]

    @property
    def index(self) -> int:
        return self._index

    @property
    def attempts(self) -> int:
        return self._attempts

    def on_result(self, succeeded: bool) -> str:
        """记录一次导航结果，返回下一步动作。"""
        if self.current is None:
            raise RuntimeError('巡检已结束，不能再调用 on_result()')

        if succeeded:
            self._advance()
            return self.DONE if self.current is None else self.NEXT

        self._attempts += 1
        if self._attempts <= self._max_retries:
            return self.RETRY

        self._advance()
        return self.DONE if self.current is None else self.SKIP

    def _advance(self) -> None:
        self._index += 1
        self._attempts = 0
