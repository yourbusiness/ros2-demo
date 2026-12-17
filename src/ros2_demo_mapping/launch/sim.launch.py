"""第 1 层：Gazebo（15×10 厂房）+ TB3 + 桥接 + robot_state_publisher。

不含 SLAM，也不含 RViz。单独排查仿真层的问题时用这一层；
日常建图用 mapping.launch.py（第 1 层 + slam.launch.py + RViz）。

默认世界是本包的 worlds/factory_60x30.sdf.xacro，机器人在 (0, 0) 出生、朝 +x。
这样 slam_toolbox 建图时 map 坐标系的原点就是出生点。

用法：
  ros2 launch ros2_demo_mapping sim.launch.py
  ros2 launch ros2_demo_mapping sim.launch.py headless:=false      # 同时打开 Gazebo 界面
  ros2 launch ros2_demo_mapping sim.launch.py x_pose:=0.0 y_pose:=0.0 yaw:=0.0
"""
import os
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
    SetLaunchConfiguration,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit, OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    pkg_dir = get_package_share_directory('ros2_demo_mapping')
    sim_dir = get_package_share_directory('nav2_minimal_tb3_sim')

    world = LaunchConfiguration('world')
    headless = LaunchConfiguration('headless')
    use_sim_time = LaunchConfiguration('use_sim_time')

    with open(os.path.join(sim_dir, 'urdf', 'turtlebot3_waffle.urdf'), 'r') as urdf_file:
        robot_description = urdf_file.read()

    # 世界文件是 xacro，gz sim 只认展开后的 SDF，先展开到临时文件。
    # 临时文件在真正启动时才由 make_temp_sdf 创建：--show-args 只加载这个文件、
    # 不执行动作，所以不会留下文件。
    world_sdf = LaunchConfiguration('world_sdf')
    expand_world = ExecuteProcess(
        cmd=['xacro', '-o', world_sdf, ['headless:=', headless], world])

    # 桥接（parameter_bridge）和放车（create）都来自上游；
    # 它还会设置 GZ_SIM_RESOURCE_PATH，所以要排在 gz server 前面
    spawn_tb3 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(sim_dir, 'launch', 'spawn_tb3.launch.py')),
        launch_arguments={
            'robot_name': 'turtlebot3_waffle',
            'x_pose': LaunchConfiguration('x_pose'),
            'y_pose': LaunchConfiguration('y_pose'),
            'z_pose': LaunchConfiguration('z_pose'),
            'yaw': LaunchConfiguration('yaw'),
        }.items(),
    )

    # macOS 上 Gazebo 的 server 和 GUI 必须分成两个进程才稳定
    gz_server = ExecuteProcess(
        cmd=['gz', 'sim', '-r', '-s', '-v', '3', world_sdf],
        name='gz_server',
        output='screen',
    )
    # 不能直接 IfCondition(headless)：字符串 "false" 会被当成 Python 代码执行
    gui_enabled = IfCondition(
        PythonExpression(["'", headless, "'.lower() != 'true'"]))
    gz_gui = ExecuteProcess(
        cmd=['gz', 'sim', '-g', '-v', '3'],
        name='gz_gui',
        output='screen',
        condition=gui_enabled,
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'robot_description': robot_description,
        }],
    )

    # 世界展开完成后才启动后面的，避免 gz 读到还没写完的文件
    start_after_world = RegisterEventHandler(OnProcessExit(
        target_action=expand_world,
        on_exit=[spawn_tb3, gz_server, gz_gui, robot_state_publisher],
    ))

    def make_temp_sdf(context):
        fd, path = tempfile.mkstemp(prefix='ros2_demo_mapping_', suffix='.sdf')
        os.close(fd)
        return [SetLaunchConfiguration('world_sdf', path)]

    def remove_temp_sdf(context):
        path = world_sdf.perform(context)
        if path and os.path.exists(path):
            os.remove(path)
        return []

    remove_temp = RegisterEventHandler(OnShutdown(
        on_shutdown=[OpaqueFunction(function=remove_temp_sdf)],
    ))
    make_temp = OpaqueFunction(function=make_temp_sdf)

    return LaunchDescription([
        DeclareLaunchArgument(
            'world',
            default_value=os.path.join(
                pkg_dir, 'worlds', 'factory_60x30.sdf.xacro'),
            description='世界的 xacro 文件（默认：本包的 15×10 厂房）'),
        DeclareLaunchArgument(
            'headless', default_value='true',
            description='true 时不加载 SceneBroadcaster，也不打开 Gazebo 界面'),
        DeclareLaunchArgument(
            'use_sim_time', default_value='true'),
        # 出生点就是 map 坐标系的原点；改这里会同时改变 SLAM 的 map 原点
        DeclareLaunchArgument('x_pose', default_value='0.00'),
        DeclareLaunchArgument('y_pose', default_value='0.00'),
        DeclareLaunchArgument('z_pose', default_value='0.01'),
        DeclareLaunchArgument('yaw', default_value='0.00'),
        make_temp,
        expand_world,
        remove_temp,
        start_after_world,
    ])
