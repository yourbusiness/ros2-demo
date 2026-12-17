"""关卡 09 · 分层启动第 1 层：Gazebo + TB3 + 桥接 + robot_state_publisher。

不含 Nav2 / SLAM，只负责把仿真世界和机器人跑起来。后续在另外的终端里
启动 slam_toolbox 和遥操作，这样每一层出问题都能单独定位。

默认世界是项目自己的 12 m × 10 m 厂房，机器人在 (0, 0, 0) 出生、朝 +x。
这样 slam_toolbox 建图时 map 坐标系的原点就是出生点，后续 AMCL 可以直接
用 (0, 0, 0) 作为初始位姿。

用法：
  ros2 launch ros2_demo_bringup tb3_gazebo.launch.py
  ros2 launch ros2_demo_bringup tb3_gazebo.launch.py headless:=true
  ros2 launch ros2_demo_bringup tb3_gazebo.launch.py \
      world:=/opt/homebrew/opt/ros2-jazzy/share/nav2_minimal_tb3_sim/worlds/tb3_sandbox.sdf.xacro \
      x_pose:=-2.0 y_pose:=-0.5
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
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit, OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    bringup_dir = get_package_share_directory('ros2_demo_bringup')
    sim_dir = get_package_share_directory('nav2_minimal_tb3_sim')
    nav2_dir = get_package_share_directory('nav2_bringup')

    namespace = LaunchConfiguration('namespace')
    use_sim_time = LaunchConfiguration('use_sim_time')
    headless = LaunchConfiguration('headless')
    use_rviz = LaunchConfiguration('use_rviz')
    world = LaunchConfiguration('world')
    robot_name = LaunchConfiguration('robot_name')
    robot_sdf = LaunchConfiguration('robot_sdf')

    urdf = os.path.join(sim_dir, 'urdf', 'turtlebot3_waffle.urdf')
    with open(urdf, 'r') as infp:
        robot_description = infp.read()

    # 世界文件是 xacro，gz sim 只认展开后的 SDF，先展开到临时文件
    world_sdf = tempfile.mktemp(prefix='ros2_demo_', suffix='.sdf')
    expand_world = ExecuteProcess(
        cmd=['xacro', '-o', world_sdf, ['headless:=', headless], world])

    # headless 为 true 时不启动 Gazebo GUI
    gui = PythonExpression(
        ["'false' if '", headless, "'.lower() == 'true' else 'true'"])

    gz_split = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup_dir, 'launch', 'gz_split.launch.py')),
        launch_arguments={'world': world_sdf, 'gui': gui}.items(),
    )

    spawn_tb3 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(sim_dir, 'launch', 'spawn_tb3.launch.py')),
        launch_arguments={
            'namespace': namespace,
            'robot_name': robot_name,
            'robot_sdf': robot_sdf,
            'x_pose': LaunchConfiguration('x_pose'),
            'y_pose': LaunchConfiguration('y_pose'),
            'z_pose': LaunchConfiguration('z_pose'),
            'roll': LaunchConfiguration('roll'),
            'pitch': LaunchConfiguration('pitch'),
            'yaw': LaunchConfiguration('yaw'),
        }.items(),
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        namespace=namespace,
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'robot_description': robot_description,
        }],
        remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')],
    )

    rviz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_dir, 'launch', 'rviz_launch.py')),
        # 不能直接 IfCondition(use_rviz)：字符串 "false" 会被当成 Python
        # 代码执行，报 name 'false' is not defined。
        condition=IfCondition(
            PythonExpression(["'", use_rviz, "'.lower() == 'true'"])),
        launch_arguments={
            'namespace': namespace,
            'use_namespace': 'false',
            'use_sim_time': use_sim_time,
            'rviz_config': os.path.join(
                nav2_dir, 'rviz', 'nav2_default_view.rviz'),
        }.items(),
    )

    # 世界展开完成后再启动 Gazebo / 机器人，避免 gz 读到还没写好的文件
    start_after_world = RegisterEventHandler(OnProcessExit(
        target_action=expand_world,
        on_exit=[spawn_tb3, gz_split, robot_state_publisher, rviz],
    ))

    def remove_temp_sdf(context):
        if os.path.exists(world_sdf):
            os.remove(world_sdf)
        return []

    remove_temp = RegisterEventHandler(OnShutdown(
        on_shutdown=[OpaqueFunction(function=remove_temp_sdf)],
    ))

    return LaunchDescription([
        DeclareLaunchArgument(
            'world',
            default_value=os.path.join(
                bringup_dir, 'worlds', 'factory_12x10.sdf.xacro'),
            description='TB3 世界的 xacro 文件（默认：项目厂房）'),
        DeclareLaunchArgument(
            'headless', default_value='false',
            description='true 时不加载 SceneBroadcaster，也不开 Gazebo GUI'),
        DeclareLaunchArgument(
            'use_sim_time', default_value='true'),
        DeclareLaunchArgument(
            'use_rviz', default_value='true'),
        DeclareLaunchArgument(
            'namespace', default_value=''),
        DeclareLaunchArgument(
            'robot_name', default_value='turtlebot3_waffle'),
        DeclareLaunchArgument(
            'robot_sdf',
            default_value=os.path.join(sim_dir, 'urdf', 'gz_waffle.sdf.xacro')),
        # 厂房地图的坐标原点就是出生点；改这里会同时影响 SLAM 的 map 原点和
        # AMCL 的 initial_pose (0, 0, 0)，不要随手改。
        DeclareLaunchArgument('x_pose', default_value='0.00'),
        DeclareLaunchArgument('y_pose', default_value='0.00'),
        DeclareLaunchArgument('z_pose', default_value='0.01'),
        DeclareLaunchArgument('roll', default_value='0.00'),
        DeclareLaunchArgument('pitch', default_value='0.00'),
        DeclareLaunchArgument('yaw', default_value='0.00'),
        expand_world,
        remove_temp,
        start_after_world,
    ])
