"""场地配置（SiteConfig）：把地图、出生点、巡检点位、路线和启动入口绑成一套。

YAML 是扁平的顶层键，bash 脚本可以用 awk 直接读，不依赖 PyYAML。
路径可以写绝对路径，也可以写相对工作空间根目录的路径。
"""

from dataclasses import dataclass, fields
import os
from pathlib import Path

import yaml

from ros2_demo_robot_profile.robot_profile import (
    ProfileConfigError,
    load_robot_profile,
    resolve_robot_profile,
)

__all__ = [
    'SiteConfig',
    'SiteConfigError',
    'default_site_path',
    'load_site_and_profile',
    'load_site_config',
    'resolve_path',
    'resolve_site_ref',
]

_SITE_SOURCE_REL = Path('src') / 'ros2_demo_robot_profile' / 'config' / 'sites' / 'go2_factory_20x15_sim.yaml'


class SiteConfigError(ProfileConfigError):
    """场地配置缺失或内容不合法时抛出。"""


@dataclass(frozen=True)
class SiteConfig:
    name: str
    mode: str
    robot_profile: str
    map_yaml: str
    dock_yaml: str
    patrol_config: str
    slam_params_file: str
    nav2_params_file: str
    bringup_launch: str
    runtime_pattern: str = ''
    auto_route: str = ''
    inner_route: str = ''
    runtime_env: str = ''


_REQUIRED_STR_FIELDS = (
    'name', 'mode', 'robot_profile', 'map_yaml', 'dock_yaml', 'patrol_config',
    'slam_params_file', 'nav2_params_file', 'bringup_launch',
)
_OPTIONAL_STR_FIELDS = ('runtime_pattern', 'auto_route', 'inner_route', 'runtime_env')
_SITE_KEYS = frozenset(item.name for item in fields(SiteConfig))


def load_site_config(path) -> SiteConfig:
    """读取并校验场地配置 YAML。不合法时抛 SiteConfigError。"""
    config_path = Path(path).expanduser()
    if not config_path.is_file():
        raise SiteConfigError(f'场地配置文件不存在: {config_path}')
    try:
        with config_path.open('r', encoding='utf-8') as stream:
            raw = yaml.safe_load(stream)
    except yaml.YAMLError as exc:
        raise SiteConfigError(f'场地配置 YAML 解析失败: {exc}') from exc
    if not isinstance(raw, dict):
        raise SiteConfigError('场地配置顶层必须是映射')
    unknown = sorted(str(key) for key in set(raw) - _SITE_KEYS)
    if unknown:
        raise SiteConfigError(f'场地配置包含未知字段: {", ".join(unknown)}')

    values = {}
    for key in _REQUIRED_STR_FIELDS:
        value = raw.get(key)
        if not isinstance(value, str) or not value.strip():
            raise SiteConfigError(f'{key} 必须是非空字符串')
        values[key] = value.strip()
    for key in _OPTIONAL_STR_FIELDS:
        value = raw.get(key, '')
        if not isinstance(value, str):
            raise SiteConfigError(f'{key} 必须是字符串')
        values[key] = value.strip()
    if values['mode'] not in ('sim', 'real'):
        raise SiteConfigError(f"mode 必须是 sim 或 real，现在是 {values['mode']!r}")
    return SiteConfig(**values)


def resolve_path(value: str, workspace_root) -> Path:
    """把配置里的路径解析成绝对路径：绝对路径原样，相对路径按工作空间根目录。"""
    path = Path(value).expanduser()
    if path.is_absolute():
        return path
    return Path(workspace_root).expanduser() / path


def _site_config_dirs() -> list[Path]:
    directories = []
    try:
        from ament_index_python.packages import get_package_share_directory
        directories.append(Path(get_package_share_directory('ros2_demo_robot_profile')) / 'config' / 'sites')
    except Exception:  # noqa: BLE001 - 没 source ROS 环境时退回源码目录
        pass
    directories.append(Path(__file__).resolve().parents[1] / 'config' / 'sites')
    return directories


def resolve_site_ref(ref: str, workspace_root) -> Path:
    """按绝对路径、相对工作空间路径或配置名（如 go2_factory_20x15_sim）找场地配置。"""
    if not isinstance(ref, str) or not ref.strip():
        raise SiteConfigError('site 必须是非空字符串')
    text = ref.strip()
    path = Path(text).expanduser()
    candidates = [path] if path.is_absolute() else [path, Path(workspace_root).expanduser() / path]
    if path.suffix == '':
        for directory in _site_config_dirs():
            candidates.append(directory / f'{text}.yaml')
    for candidate in candidates:
        if candidate.is_file():
            return candidate
    tried = ', '.join(str(candidate) for candidate in candidates)
    raise SiteConfigError(f'找不到场地配置 {ref!r}（尝试过：{tried}）')


def default_site_path(workspace_root) -> Path:
    """默认场地：环境变量 ROS2_DEMO_SITE（路径或配置名），否则 Go2 20×15 仿真。"""
    override = os.environ.get('ROS2_DEMO_SITE', '').strip()
    if override:
        return resolve_site_ref(override, workspace_root)
    source_candidate = Path(workspace_root).expanduser() / _SITE_SOURCE_REL
    if source_candidate.is_file():
        return source_candidate
    for directory in _site_config_dirs():
        candidate = directory / _SITE_SOURCE_REL.name
        if candidate.is_file():
            return candidate
    raise SiteConfigError(f'找不到默认场地配置：{source_candidate}')


def load_site_and_profile(site_ref: str | None, workspace_root):
    """加载场地配置和它指向的机器人配置，并确认两边 mode 一致。"""
    site_path = default_site_path(workspace_root) if not site_ref else resolve_site_ref(site_ref, workspace_root)
    site = load_site_config(site_path)
    if Path(site.robot_profile).is_absolute():
        profile = load_robot_profile(site.robot_profile)
    else:
        profile = resolve_robot_profile(site.robot_profile, workspace_root)
    if site.mode != profile.mode:
        raise SiteConfigError(
            f'场地 {site.name} 的 mode={site.mode} 和机器人配置 {profile.name} 的 '
            f'mode={profile.mode} 不一致')
    return site, profile
