"""一键建图：Gazebo（15×10 厂房）+ TB3 + slam_toolbox + RViz。

它把两层串起来，再加一个 RViz：
  sim.launch.py    世界、机器人、传感器、桥接、TF
  slam.launch.py   slam_toolbox，发 /map 和 map→odom
SLAM 随仿真一起启动，所以“先起 SLAM 再动车”自动满足。

想单独排查某一层时，不要用这个文件，按终端分别启动 sim.launch.py 和 slam.launch.py。

和旧流程（ros2_demo_bringup/tb3_gazebo.launch.py + 上游 rviz_launch.py）的两点不同：
  - RViz 是这里的一个普通节点，关掉 RViz 窗口不会连 Gazebo、SLAM 一起停；
  - 用的是建图专用视图 rviz/mapping.rviz，没有 Navigation 2 面板，没有 Startup 按钮。

用法：
  ros2 launch ros2_demo_mapping mapping.launch.py
  ros2 launch ros2_demo_mapping mapping.launch.py use_rviz:=false
  ros2 launch ros2_demo_mapping mapping.launch.py headless:=false   # 同时打开 Gazebo 界面
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    pkg_dir = get_package_share_directory('ros2_demo_mapping')
    launch_dir = os.path.join(pkg_dir, 'launch')

    world = LaunchConfiguration('world')
    headless = LaunchConfiguration('headless')
    use_rviz = LaunchConfiguration('use_rviz')
    use_sim_time = LaunchConfiguration('use_sim_time')
    slam_params_file = LaunchConfiguration('slam_params_file')

    sim = IncludeLaunchDescription(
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

    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(launch_dir, 'slam.launch.py')),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'slam_params_file': slam_params_file,
        }.items(),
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
                pkg_dir, 'worlds', 'factory_60x30.sdf.xacro'),
            description='世界的 xacro 文件（默认：本包的 15×10 厂房）'),
        DeclareLaunchArgument(
            'headless', default_value='true',
            description='true 时不打开 Gazebo 界面'),
        DeclareLaunchArgument(
            'use_rviz', default_value='true',
            description='是否打开 RViz（建图专用视图）'),
        DeclareLaunchArgument(
            'use_sim_time', default_value='true',
            description='仿真设 true（用 /clock）；实机设 false'),
        DeclareLaunchArgument(
            'slam_params_file',
            default_value=os.path.join(pkg_dir, 'config', 'slam_params.yaml'),
            description='slam_toolbox 的参数文件'),
        DeclareLaunchArgument('x_pose', default_value='0.00'),
        DeclareLaunchArgument('y_pose', default_value='0.00'),
        DeclareLaunchArgument('z_pose', default_value='0.01'),
        DeclareLaunchArgument('yaw', default_value='0.00'),
        sim,
        slam,
        rviz,
    ])
