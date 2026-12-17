"""机器人与场地配置抽象。

  robot_profile  单个机器人/仿真机型的接口与体检参数（RobotProfile）
  site_config    一套地图、点位、路线、启动入口的场地配置（SiteConfig）
"""
from ros2_demo_robot_profile.robot_profile import (
    DEFAULT_NAV2_LIFECYCLE_NODES,
    Frames,
    LidarConfig,
    MotionConfig,
    Nav2Config,
    ProfileConfigError,
    RobotProfile,
    Sensors,
    Topics,
    load_robot_profile,
    resolve_robot_profile,
    workspace_root_from_env,
)
from ros2_demo_robot_profile.site_config import (
    SiteConfig,
    default_site_path,
    load_site_and_profile,
    load_site_config,
    resolve_path,
    resolve_site_ref,
)

__all__ = [
    'DEFAULT_NAV2_LIFECYCLE_NODES',
    'Frames',
    'LidarConfig',
    'MotionConfig',
    'Nav2Config',
    'ProfileConfigError',
    'RobotProfile',
    'Sensors',
    'SiteConfig',
    'Topics',
    'default_site_path',
    'load_robot_profile',
    'load_site_and_profile',
    'load_site_config',
    'resolve_path',
    'resolve_robot_profile',
    'resolve_site_ref',
    'workspace_root_from_env',
]
