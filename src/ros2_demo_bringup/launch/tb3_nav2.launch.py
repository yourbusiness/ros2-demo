"""关卡 10 · 一键启动：Gazebo + TB3 + 桥接 + Nav2(AMCL) + RViz。

它只是把分层启动的两层串起来：
  第 1 层 tb3_gazebo.launch.py：世界、机器人、传感器、桥接、TF、RViz
  第 2 层 tb3_navigation.launch.py：地图、AMCL、规划、控制、行为树

想单独排查某一层时，不要用这个文件，按终端 1 / 终端 2 分别启动。

默认仍是 12×10 厂房和 maps/factory_12x10.yaml；Q10 现在改用 15×10 的
factory_60x30，启动时传 world/map（见 docs/question.md Q10.4）。机器人出生在
(0, 0, 0)、朝 +x，与 SLAM 建图时的 map 原点一致。

用法：
  ros2 launch ros2_demo_bringup tb3_nav2.launch.py
  ros2 launch ros2_demo_bringup tb3_nav2.launch.py headless:=true use_rviz:=false
  ros2 launch ros2_demo_bringup tb3_nav2.launch.py \
      map:=$HOME/Desktop/ros2-demo/src/ros2_demo_navigation/maps/factory_12x10.yaml
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    bringup_dir = get_package_share_directory('ros2_demo_bringup')
    demo_nav_dir = get_package_share_directory('ros2_demo_navigation')

    world = LaunchConfiguration('world')
    headless = LaunchConfiguration('headless')
    use_rviz = LaunchConfiguration('use_rviz')
    map_yaml = LaunchConfiguration('map')
    params_file = LaunchConfiguration('params_file')
    use_sim_time = LaunchConfiguration('use_sim_time')
    autostart = LaunchConfiguration('autostart')
    use_composition = LaunchConfiguration('use_composition')
    initial_pose_x = LaunchConfiguration('initial_pose_x')
    initial_pose_y = LaunchConfiguration('initial_pose_y')
    initial_pose_yaw = LaunchConfiguration('initial_pose_yaw')

    robot = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup_dir, 'launch', 'tb3_gazebo.launch.py')),
        launch_arguments={
            'world': world,
            'headless': headless,
            'use_rviz': use_rviz,
            'use_sim_time': use_sim_time,
        }.items(),
    )

    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup_dir, 'launch', 'tb3_navigation.launch.py')),
        launch_arguments={
            'map': map_yaml,
            'params_file': params_file,
            'use_sim_time': use_sim_time,
            'autostart': autostart,
            'use_composition': use_composition,
            'initial_pose_x': initial_pose_x,
            'initial_pose_y': initial_pose_y,
            'initial_pose_yaw': initial_pose_yaw,
        }.items(),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'world',
            default_value=os.path.join(
                bringup_dir, 'worlds', 'factory_12x10.sdf.xacro'),
            description='TB3 world xacro (default: the factory used for mapping)'),
        DeclareLaunchArgument(
            'headless', default_value='false',
            description='true = no Gazebo GUI / SceneBroadcaster'),
        DeclareLaunchArgument(
            'use_rviz', default_value='true',
            description='Start RViz with the Nav2 default view'),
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
            'use_sim_time', default_value='true'),
        DeclareLaunchArgument(
            'autostart', default_value='true'),
        DeclareLaunchArgument(
            'use_composition', default_value='false',
            description='false = each Nav2 server is its own process'),
        DeclareLaunchArgument(
            'initial_pose_x', default_value='0.0',
            description='AMCL initial pose x in the map frame'),
        DeclareLaunchArgument(
            'initial_pose_y', default_value='0.0',
            description='AMCL initial pose y in the map frame'),
        DeclareLaunchArgument(
            'initial_pose_yaw', default_value='0.0',
            description='AMCL initial pose yaw in the map frame (rad)'),
        robot,
        nav2,
    ])
