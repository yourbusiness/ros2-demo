"""出生点（充电点）位姿：从 config/dock.yaml 读。建图和巡检的 launch、路线测试、巡检点测试共用。"""
import math
import os

import yaml
from ament_index_python.packages import get_package_share_directory

DOCK_YAML = os.path.join(get_package_share_directory('ros2_demo_go2_mapping'), 'config', 'dock.yaml')
DOCK_KEYS = ('x', 'y', 'yaw')


class DockPoseError(Exception):
    """dock.yaml 读不到，或者内容不对。"""


def load_dock_pose(path=DOCK_YAML):
    """返回 {'x': float, 'y': float, 'yaw': float}：世界坐标，也就是 odom / map 坐标。"""
    try:
        with open(path, encoding='utf-8') as stream:
            data = yaml.safe_load(stream)
    except (OSError, yaml.YAMLError) as exc:
        raise DockPoseError(f'读取出生点配置失败：{path}：{exc}') from exc
    if not isinstance(data, dict):
        raise DockPoseError(f'dock.yaml 的内容必须是“键: 值”：{path}')
    missing = [key for key in DOCK_KEYS if key not in data]
    if missing:
        raise DockPoseError(f'dock.yaml 缺少键 {missing}，必须有 {list(DOCK_KEYS)}（{path}）')
    pose = {}
    for key in DOCK_KEYS:
        value = data.get(key)
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
            raise DockPoseError(f'dock.yaml 的 {key} 必须是有限数字，现在是 {value!r}（{path}）')
        pose[key] = float(value)
    unknown = sorted(set(data) - set(DOCK_KEYS))
    if unknown:
        raise DockPoseError(f'dock.yaml 有不认识的键 {unknown}，只允许 {list(DOCK_KEYS)}（{path}）')
    return pose


def launch_value(value):
    """launch 参数默认值用的字符串。两位小数的舍入误差是 5 mm，不到地图一格的十分之一。"""
    return f'{float(value):.2f}'
