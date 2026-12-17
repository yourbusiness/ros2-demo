"""关卡 10 · 分层启动第 2 层：Nav2 完整栈（地图 + AMCL + 规划 / 控制 / 行为树）。

这一层只负责 Nav2，不启动 Gazebo。终端 1 先用 tb3_gazebo.launch.py 把
仿真、机器人、传感器和 TF 跑起来，再在终端 2 启动本文件。

为什么在 launch 里覆盖 AMCL 初始位姿：
  用 slam_toolbox 建图时，map 坐标系的原点就是机器人开始建图的位置。
  机器人每次都在同一个出生点，所以它在 map 里的初始位姿是 (0, 0, 0)。
  nav2_params.yaml 里保留的 (-2.0, -0.5) 是给 nav2_bringup 自带 stock
  地图（世界坐标系，origin 为 -10,-10）用的。这里用 RewrittenYaml 只
  覆盖这三个值，不改共享的参数文件。

默认加载项目自己的厂房地图 maps/factory_12x10.yaml；这张图由关卡 09 的
slam_toolbox 生成，map 原点是机器人出生点，所以 initial_pose 用 (0, 0, 0)。

用法：
  ros2 launch ros2_demo_bringup tb3_navigation.launch.py
  ros2 launch ros2_demo_bringup tb3_navigation.launch.py map:=/abs/path.yaml
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    nav2_dir = get_package_share_directory('nav2_bringup')
    demo_nav_dir = get_package_share_directory('ros2_demo_navigation')

    map_yaml = LaunchConfiguration('map')
    params_file = LaunchConfiguration('params_file')
    use_sim_time = LaunchConfiguration('use_sim_time')
    autostart = LaunchConfiguration('autostart')
    use_composition = LaunchConfiguration('use_composition')
    initial_pose_x = LaunchConfiguration('initial_pose_x')
    initial_pose_y = LaunchConfiguration('initial_pose_y')
    initial_pose_yaw = LaunchConfiguration('initial_pose_yaw')

    # nav2_bringup 内部用 IfCondition(use_composition) 判断，而 IfCondition
    # 会把字符串 "false" 当成 Python 代码执行。这里统一转成 "True"/"False"。
    use_composition_arg = PythonExpression([
        "'True' if '", use_composition, "'.lower() == 'true' else 'False'"])

    # 只改 AMCL 的三个初始位姿参数，其余参数原样传给 Nav2。
    # 这样 nav2_params.yaml 可以同时服务 stock 地图和本项目的 SLAM 地图。
    configured_params = RewrittenYaml(
        source_file=params_file,
        param_rewrites={
            'initial_pose.x': initial_pose_x,
            'initial_pose.y': initial_pose_y,
            'initial_pose.yaw': initial_pose_yaw,
        },
        convert_types=True,
    )

    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_dir, 'launch', 'bringup_launch.py')),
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
            default_value=os.path.join(
                demo_nav_dir, 'maps', 'factory_12x10.yaml'),
            description='Map YAML file to load (paired with its .pgm)'),
        DeclareLaunchArgument(
            'params_file',
            default_value=os.path.join(
                demo_nav_dir, 'config', 'nav2_params.yaml'),
            description='Full path to the Nav2 parameters file'),
        DeclareLaunchArgument(
            'use_sim_time', default_value='true',
            description='Use the Gazebo /clock instead of system time'),
        DeclareLaunchArgument(
            'autostart', default_value='true',
            description='Activate all lifecycle nodes automatically'),
        DeclareLaunchArgument(
            'use_composition', default_value='false',
            description='false = each Nav2 server is its own process '
                        '(easier to inspect on macOS); true = one container'),
        DeclareLaunchArgument(
            'initial_pose_x', default_value='0.0',
            description='AMCL initial pose x in the map frame'),
        DeclareLaunchArgument(
            'initial_pose_y', default_value='0.0',
            description='AMCL initial pose y in the map frame'),
        DeclareLaunchArgument(
            'initial_pose_yaw', default_value='0.0',
            description='AMCL initial pose yaw in the map frame (rad)'),
        nav2,
    ])
