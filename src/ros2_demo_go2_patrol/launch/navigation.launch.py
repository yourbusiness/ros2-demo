"""巡检的导航层：地图 + AMCL + Nav2（规划、控制、行为树），不含机器人 bringup 和 RViz。

复用 nav2_bringup 的 bringup_launch.py 和项目共享的 Nav2 参数文件；
机器人相关值来自场地配置（ROS2_DEMO_SITE，默认 Go2 仿真）指向的机器人配置和 dock：
  robot_base_frame / base_frame_id → profile.frames.base
  robot_radius                     → profile.motion.robot_radius
  scan_topic / odom_topic          → profile 的话题
  laser_max_range / laser_min_range → profile.lidar 范围
  vx_max / wz_max                  → profile.motion 速度上限
  initial_pose.x / .y / .yaw       → 场地 dock.yaml（出生点/充电点）
其余参数不复制、不改动，由 params_file 参数决定。
地图由 map 参数交给 nav2_bringup 加载，默认是场地配置里的 map_yaml。

日常巡检用 patrol.launch.py 一键启动；单独排查导航层问题时才直接用这个文件。

用法：
  ros2 launch ros2_demo_go2_patrol navigation.launch.py
  ros2 launch ros2_demo_go2_patrol navigation.launch.py map:=/abs/path/map.yaml
  ROS2_DEMO_SITE=src/ros2_demo_rosdog_bringup/config/site.yaml \
    ros2 launch ros2_demo_go2_patrol navigation.launch.py
  ros2 launch ros2_demo_go2_patrol navigation.launch.py --show-args
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from nav2_common.launch import RewrittenYaml

from ros2_demo_go2_mapping.dock_pose import launch_value, load_dock_pose
from ros2_demo_robot_profile.site_config import (
    load_site_and_profile,
    resolve_path,
)


def _workspace_root() -> str:
    share = get_package_share_directory('ros2_demo_go2_patrol')
    return os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(share))))


def _load_site_profile():
    workspace_root = _workspace_root()
    return workspace_root, load_site_and_profile(
        os.environ.get('ROS2_DEMO_SITE') or None, workspace_root)


def default_map_yaml():
    """场地配置里的地图 yaml（默认是建图后转正的 factory_20x15）。"""
    workspace_root, (site, _profile) = _load_site_profile()
    return str(resolve_path(site.map_yaml, workspace_root))


def double_param(value):
    """改写表里的浮点值要写成带小数点的字符串。

    RewrittenYaml 的 convert_types 按“有没有小数点”把字符串转成 float 或 int：
    f'{25.0:g}' 得到 "25"，会被当成整数覆盖原参数的 double 类型，
    节点声明参数时抛 InvalidParameterTypeException，进程直接退出。
    """
    return str(float(value))


def launch_double_param(value):
    """launch 参数（启动时才能求值）同样强制写成浮点字符串。"""
    return PythonExpression(["str(float('", value, "'))"])


def param_rewrites(profile, initial_pose_x, initial_pose_y, initial_pose_yaw):
    """给 RewrittenYaml 的改写表；值都必须是字符串或 launch 表达式。"""
    return {
        'robot_base_frame': profile.frames.base,
        'base_frame_id': profile.frames.base,
        'robot_radius': double_param(profile.motion.robot_radius),
        'scan_topic': profile.topics.scan,
        'odom_topic': profile.topics.odom,
        'laser_max_range': double_param(profile.lidar.range_max),
        'laser_min_range': double_param(profile.lidar.range_min),
        'vx_max': double_param(profile.motion.max_linear_speed_mps),
        'wz_max': double_param(profile.motion.max_angular_speed_rps),
        'initial_pose.x': launch_double_param(initial_pose_x),
        'initial_pose.y': launch_double_param(initial_pose_y),
        'initial_pose.yaw': launch_double_param(initial_pose_yaw),
    }


def generate_launch_description():
    nav2_dir = get_package_share_directory('nav2_bringup')
    workspace_root, (site, profile) = _load_site_profile()
    dock_path = resolve_path(site.dock_yaml, workspace_root)
    dock = load_dock_pose(str(dock_path))

    map_yaml = LaunchConfiguration('map')
    params_file = LaunchConfiguration('params_file')
    use_sim_time = LaunchConfiguration('use_sim_time')
    autostart = LaunchConfiguration('autostart')
    use_composition = LaunchConfiguration('use_composition')
    initial_pose_x = LaunchConfiguration('initial_pose_x')
    initial_pose_y = LaunchConfiguration('initial_pose_y')
    initial_pose_yaw = LaunchConfiguration('initial_pose_yaw')

    # nav2_bringup 内部用 IfCondition(use_composition) 判断，而 IfCondition 会把字符串 "false" 当成 Python 代码执行。
    # 这里统一转成 "True"/"False"。
    use_composition_arg = PythonExpression([
        "'True' if '", use_composition, "'.lower() == 'true' else 'False'"])

    configured_params = RewrittenYaml(
        source_file=params_file,
        param_rewrites=param_rewrites(
            profile, initial_pose_x, initial_pose_y, initial_pose_yaw),
        convert_types=True,
    )

    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(nav2_dir, 'launch', 'bringup_launch.py')),
        launch_arguments={
            'map': map_yaml,
            'params_file': configured_params,
            'use_sim_time': use_sim_time,
            'autostart': autostart,
            'use_composition': use_composition_arg,
            'slam': 'False',
            'use_localization': 'True',
        }.items(),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'map',
            default_value=str(resolve_path(site.map_yaml, workspace_root)),
            description='地图的 yaml 文件（和它的 pgm 放在一起）；默认来自场地配置'),
        DeclareLaunchArgument(
            'params_file',
            default_value=str(resolve_path(site.nav2_params_file, workspace_root)),
            description='Nav2 参数文件；机器人相关值会在启动时被改写'),
        DeclareLaunchArgument(
            'use_sim_time', default_value='true' if profile.use_sim_time else 'false',
            description='仿真设 true（用 /clock）；实机设 false（默认由机器人配置 mode 决定）'),
        DeclareLaunchArgument(
            'autostart', default_value='true',
            description='自动把 Nav2 的各个节点激活'),
        DeclareLaunchArgument(
            'use_composition', default_value='false',
            description='false = Nav2 每个服务器各是一个进程（macOS 上用这个）；true = 合进一个容器'),
        DeclareLaunchArgument(
            'initial_pose_x', default_value=launch_value(dock['x']),
            description='AMCL 初始位姿的 x（map 坐标系）；默认是场地 dock（出生点=充电点）'),
        DeclareLaunchArgument(
            'initial_pose_y', default_value=launch_value(dock['y']),
            description='AMCL 初始位姿的 y（map 坐标系）；默认是场地 dock'),
        DeclareLaunchArgument(
            'initial_pose_yaw', default_value=launch_value(dock['yaw']),
            description='AMCL 初始位姿的朝向（弧度）；默认是场地 dock'),
        nav2,
    ])
