"""第 1 层：Gazebo（20×15 对称厂房）+ Go2 + 桥接 + robot_state_publisher。

不含 SLAM，也不含 RViz。单独排查仿真层的问题时用这一层；
日常建图用 mapping.launch.py（第 1 层 + slam.launch.py + RViz + 体检）。

默认世界是本包的 worlds/factory_20x15.sdf.xacro，Go2 出生在充电桩前（东门北侧墙边），车头朝充电桩，
出生高度 z = 0（base_footprint 贴地）。出生位姿的唯一出处是 config/dock.yaml：它同时是充电点和巡检的出发点。
odom、map 坐标系的原点仍是厂房中心 (0, 0)，和出生点在哪里无关。

robot_state_publisher 和放车用的是同一份模型（/robot_description 话题）：xacro 展开 + 站姿设成关节零位。
机身靠两个隐藏的轮子行走；腿不参与受力，由 gait_anim 节点按速度做对角小跑动画。

用法：
  ros2 launch ros2_demo_go2_mapping sim.launch.py
  ros2 launch ros2_demo_go2_mapping sim.launch.py headless:=true    # 不打开 Gazebo 界面
  ros2 launch ros2_demo_go2_mapping sim.launch.py world:=<别的世界 xacro>
"""
import os
import sys
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable,
    DeclareLaunchArgument,
    ExecuteProcess,
    OpaqueFunction,
    RegisterEventHandler,
    SetLaunchConfiguration,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit, OnShutdown
from launch.substitutions import Command, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node

from ros2_demo_go2_mapping.dock_pose import launch_value, load_dock_pose

# Gazebo 里的模型名。config/go2_bridge.yaml 里的 /model/<模型名>/... 必须和它一致
MODEL_NAME = 'go2'


def generate_launch_description():
    pkg_dir = get_package_share_directory('ros2_demo_go2_mapping')
    dock = load_dock_pose()
    # Go2 的网格在 ros2_demo_description 里；URDF 转 SDF 后路径会变成
    # model://ros2_demo_description/...，要把它所在的 share 目录告诉 Gazebo
    desc_share_parent = os.path.dirname(
        get_package_share_directory('ros2_demo_description'))

    world = LaunchConfiguration('world')
    headless = LaunchConfiguration('headless')
    use_sim_time = LaunchConfiguration('use_sim_time')

    # xacro 展开 + 把站姿变成关节的零位，一条命令完成（stand_pose 内部会调用 xacro）：
    # 机器人一出生就是站姿、脚不插地。robot_state_publisher 和放车用的都是这一个结果，两边模型一致。
    robot_description = Command(
        [sys.executable, ' -m ros2_demo_go2_mapping.stand_pose --xacro ',
         os.path.join(pkg_dir, 'urdf', 'go2_mapping.urdf.xacro')])

    # 世界文件是 xacro，gz sim 只认展开后的 SDF：先展开到临时文件。
    # 临时文件在真正启动时才由 make_temp_sdf 创建；--show-args 不执行动作，不会留下文件。
    world_sdf = LaunchConfiguration('world_sdf')
    expand_world = ExecuteProcess(
        cmd=['xacro', '-o', world_sdf, ['headless:=', headless], world])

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

    # 放车：从 /robot_description 话题取模型，名字固定为 go2
    spawn = Node(
        package='ros_gz_sim',
        executable='create',
        output='screen',
        arguments=[
            '-topic', 'robot_description',
            '-name', MODEL_NAME,
            '-allow_renaming', 'false',
            '-x', LaunchConfiguration('x_pose'),
            '-y', LaunchConfiguration('y_pose'),
            '-z', LaunchConfiguration('z_pose'),
            '-Y', LaunchConfiguration('yaw'),
        ],
    )

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='go2_bridge',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'config_file': os.path.join(pkg_dir, 'config', 'go2_bridge.yaml'),
        }],
    )

    # 步态动画：按 /odom 的速度让腿做对角小跑。只是外观，脚不沾地；退出前让腿回到站姿。
    # 用 python -m 直接跑，不依赖新的安装入口（改完源码即时生效，不用重新构建）。
    gait_anim = ExecuteProcess(
        cmd=[sys.executable, '-m', 'ros2_demo_go2_mapping.gait_anim'],
        name='go2_gait_anim',
        output='screen',
    )

    set_resource_path = AppendEnvironmentVariable(
        'GZ_SIM_RESOURCE_PATH', desc_share_parent)

    # 世界展开完成后才启动后面的，避免 gz 读到还没写完的文件
    start_after_world = RegisterEventHandler(OnProcessExit(
        target_action=expand_world,
        on_exit=[
            set_resource_path,
            robot_state_publisher,
            bridge,
            gait_anim,
            spawn,
            gz_server,
            gz_gui,
        ],
    ))

    def make_temp_sdf(context):
        fd, path = tempfile.mkstemp(prefix='ros2_demo_go2_mapping_', suffix='.sdf')
        os.close(fd)
        return [SetLaunchConfiguration('world_sdf', path)]

    def remove_temp_sdf(context):
        path = world_sdf.perform(context)
        if path and os.path.exists(path):
            os.remove(path)
        return []

    return LaunchDescription([
        DeclareLaunchArgument(
            'world',
            default_value=os.path.join(pkg_dir, 'worlds', 'factory_20x15.sdf.xacro'),
            description='世界的 xacro 文件（默认：本包的 20×15 对称厂房）'),
        DeclareLaunchArgument(
            'headless', default_value='true',
            description='true 时不加载 SceneBroadcaster，也不打开 Gazebo 界面'),
        DeclareLaunchArgument(
            'use_sim_time', default_value='true',
            description='仿真设 true（用 /clock）；实机设 false'),
        # 出生点就是充电点，默认值从 config/dock.yaml 读（唯一出处）。odom 和 map 的原点仍是厂房中心，
        # 所以换出生点不会让建出的图和厂房坐标对不上；但巡检要从同一个点出发，日常不要改。
        DeclareLaunchArgument(
            'x_pose', default_value=launch_value(dock['x']),
            description='Go2 出生点的 x（世界坐标）；默认是 config/dock.yaml 里的充电点'),
        DeclareLaunchArgument(
            'y_pose', default_value=launch_value(dock['y']),
            description='Go2 出生点的 y（世界坐标）；默认是 config/dock.yaml 里的充电点'),
        DeclareLaunchArgument(
            'z_pose', default_value='0.00',
            description='Go2 的 base_footprint 贴地，所以是 0；不要改成别的值'),
        DeclareLaunchArgument(
            'yaw', default_value=launch_value(dock['yaw']),
            description='Go2 出生时的朝向（弧度）；默认车头朝充电桩'),
        OpaqueFunction(function=make_temp_sdf),
        expand_world,
        RegisterEventHandler(OnShutdown(
            on_shutdown=[OpaqueFunction(function=remove_temp_sdf)])),
        start_after_world,
    ])
