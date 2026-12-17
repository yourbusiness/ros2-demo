"""一键建图：机器人 bringup（Go2 仿真或实机）+ slam_toolbox + RViz + 动车前体检。

它由三部分组成：
  sim.launch.py（仿真）或 site.bringup_launch（实机）  世界/机器人、雷达、里程计、TF
  slam.launch.py   slam_toolbox，发 /map 和 map→odom
  pre_drive_check  启动后自动做的体检，在终端里打印每一项是否通过

用环境变量 ROS2_DEMO_SITE 选择场地（默认 go2_factory_20x15_sim）；site 指向机器人配置、
地图、dock、SLAM 参数和 bringup launch。SLAM 随机器人一起启动，所以“先起 SLAM 再动车”自动满足。
看到终端里出现「体检通过」之后再开始走图。

单独排查某一层时可以按终端分别启动 bringup 和 slam.launch.py。

用法：
  ros2 launch ros2_demo_go2_mapping mapping.launch.py
  ROS2_DEMO_SITE=src/ros2_demo_rosdog_bringup/config/site.yaml \
    ros2 launch ros2_demo_go2_mapping mapping.launch.py vendor_launch:=<驱动 launch 路径>
  ros2 launch ros2_demo_go2_mapping mapping.launch.py headless:=false   # 同时打开 Gazebo 界面
  ros2 launch ros2_demo_go2_mapping mapping.launch.py use_rviz:=false
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node

from ros2_demo_go2_mapping.dock_pose import launch_value, load_dock_pose
from ros2_demo_robot_profile.site_config import (
    default_site_path,
    load_site_and_profile,
    resolve_path,
)


def _workspace_root(package_name: str) -> str:
    share = get_package_share_directory(package_name)
    return os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(share))))


def _profile_ref(site, workspace_root: str) -> str:
    candidate = resolve_path(site.robot_profile, workspace_root)
    return str(candidate) if candidate.is_file() else site.robot_profile


def generate_launch_description():
    pkg_dir = get_package_share_directory('ros2_demo_go2_mapping')
    workspace_root = _workspace_root('ros2_demo_go2_mapping')
    site_ref = os.environ.get('ROS2_DEMO_SITE') or None
    site_path = default_site_path(workspace_root) if site_ref is None else site_ref
    site, profile = load_site_and_profile(str(site_path), workspace_root)
    dock = load_dock_pose(str(resolve_path(site.dock_yaml, workspace_root)))
    launch_dir = os.path.join(pkg_dir, 'launch')
    profile_ref = _profile_ref(site, workspace_root)
    map_path = str(resolve_path(site.map_yaml, workspace_root))
    slam_path = str(resolve_path(site.slam_params_file, workspace_root))
    bringup_path = str(resolve_path(site.bringup_launch, workspace_root))
    bringup_mode = profile.mode

    world = LaunchConfiguration('world')
    headless = LaunchConfiguration('headless')
    use_rviz = LaunchConfiguration('use_rviz')
    use_sim_time = LaunchConfiguration('use_sim_time')
    slam_params_file = LaunchConfiguration('slam_params_file')

    if bringup_mode == 'sim':
        bringup = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(launch_dir, 'sim.launch.py')),
            launch_arguments={
                'world': world,
                'headless': headless,
                'use_sim_time': use_sim_time,
                'x_pose': LaunchConfiguration('x_pose'),
                'y_pose': LaunchConfiguration('y_pose'),
                'z_pose': LaunchConfiguration('z_pose'),
                'yaw': LaunchConfiguration('yaw'),
            }.items(),
        )
    else:
        bringup = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(bringup_path),
            launch_arguments={
                'robot_profile': profile_ref,
                'use_sim_time': use_sim_time,
                'vendor_launch': LaunchConfiguration('vendor_launch'),
                'urdf_file': LaunchConfiguration('urdf_file'),
            }.items(),
        )

    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(launch_dir, 'slam.launch.py')),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'slam_params_file': slam_params_file,
        }.items(),
    )

    # 体检只跑一次：轮询到全部通过就退出（退出码 0）；超过 --timeout 秒还没齐就报未通过（退出码 1）
    pre_drive_check = Node(
        package='ros2_demo_go2_mapping',
        executable='pre_drive_check',
        output='screen',
        arguments=[
            '--timeout', LaunchConfiguration('check_timeout'),
            '--profile', profile_ref,
        ],
    )

    rviz_enabled = IfCondition(
        PythonExpression(["'", use_rviz, "'.lower() == 'true'"]))
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', os.path.join(pkg_dir, 'rviz', 'mapping.rviz')],
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
        condition=rviz_enabled,
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'world',
            default_value=os.path.join(
                pkg_dir, 'worlds', 'factory_20x15.sdf.xacro'),
            description='仿真世界 xacro（仅 mode=sim 时使用；默认：建图包的 20×15 对称厂房）'),
        DeclareLaunchArgument(
            'headless', default_value='true',
            description='true 时不打开 Gazebo 界面（仅仿真）'),
        DeclareLaunchArgument(
            'use_rviz', default_value='true',
            description='是否打开 RViz（建图专用视图）'),
        DeclareLaunchArgument(
            'use_sim_time', default_value='true' if profile.use_sim_time else 'false',
            description='仿真设 true（用 /clock）；实机设 false（默认由机器人配置 mode 决定）'),
        DeclareLaunchArgument(
            'slam_params_file',
            default_value=slam_path,
            description='slam_toolbox 的参数文件（默认来自场地配置）'),
        DeclareLaunchArgument(
            'check_timeout', default_value='90.0',
            description='体检最多等多少秒（首次启动 Gazebo 要加载世界，给足余量）'),
        DeclareLaunchArgument(
            'x_pose', default_value=launch_value(dock['x']),
            description='机器人出生点的 x（世界坐标；仿真用，默认是场地 dock）'),
        DeclareLaunchArgument(
            'y_pose', default_value=launch_value(dock['y']),
            description='机器人出生点的 y（仿真用，默认是场地 dock）'),
        DeclareLaunchArgument(
            'z_pose', default_value='0.00',
            description='机器人 base frame 离地高度；仿真 Go2 贴地为 0'),
        DeclareLaunchArgument(
            'yaw', default_value=launch_value(dock['yaw']),
            description='机器人出生时的朝向（弧度；仿真用）'),
        DeclareLaunchArgument(
            'vendor_launch', default_value='',
            description='实机驱动/适配层 launch 路径（仅 mode=real；预留）'),
        DeclareLaunchArgument(
            'urdf_file', default_value='',
            description='实机官方 URDF/xacro 路径（仅 mode=real；预留）'),
        bringup,
        slam,
        rviz,
        pre_drive_check,
    ])
