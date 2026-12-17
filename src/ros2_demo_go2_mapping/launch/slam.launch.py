"""第 2 层：slam_toolbox，参数用本包自己的 config/slam_params.yaml。

单独起 SLAM 只在排障时用；日常建图用 mapping.launch.py，SLAM 会随仿真一起启动。

用法：
  ros2 launch ros2_demo_go2_mapping slam.launch.py
  ros2 launch ros2_demo_go2_mapping slam.launch.py slam_params_file:=<别的参数文件>
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    slam_dir = get_package_share_directory('slam_toolbox')
    pkg_dir = get_package_share_directory('ros2_demo_go2_mapping')

    use_sim_time = LaunchConfiguration('use_sim_time')
    slam_params_file = LaunchConfiguration('slam_params_file')

    # 节点和生命周期管理（configure → activate）都在上游 launch 里，
    # 这里只把参数文件换成自己的一份，不去改系统前缀下的文件
    slam_toolbox = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(slam_dir, 'launch', 'online_async_launch.py')),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'slam_params_file': slam_params_file,
        }.items(),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time', default_value='true',
            description='仿真设 true（用 /clock）；实机设 false'),
        DeclareLaunchArgument(
            'slam_params_file',
            default_value=os.path.join(pkg_dir, 'config', 'slam_params.yaml'),
            description='slam_toolbox 的参数文件'),
        slam_toolbox,
    ])
