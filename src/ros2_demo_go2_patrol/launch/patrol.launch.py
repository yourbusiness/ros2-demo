"""一键巡检启动：机器人 bringup（Go2 仿真或实机）+ 地图 + AMCL + Nav2 + RViz + 巡检前体检。

它由四部分组成：
  site.bringup_launch  仿真用 ros2_demo_go2_mapping/sim.launch.py；实机用 site 指向的
                       ros2_demo_rosdog_bringup/launch/robot.launch.py（预留）
  navigation.launch.py 地图、AMCL、规划、控制、行为树
  rviz/patrol.rviz     建图视图加上代价地图、路径、粒子和相机画面
  go2_patrol_preflight 启动后自动做的巡检前体检，结果打印在终端里

场地由环境变量 ROS2_DEMO_SITE 选择（默认 go2_factory_20x15_sim）。地图、dock、机器人配置都来自 site，
所以仿真/实机、不同地图和机器人只换 site，不改这个 launch。

看到终端里出现「巡检体检通过」之后，再去 T2 运行 02_run_patrol.sh。

单独排查某一层时不要用这个文件：仿真用 ros2_demo_go2_mapping 的 sim.launch.py，
实机用 ros2_demo_rosdog_bringup 的 robot.launch.py，导航层用 navigation.launch.py。

用法：
  ros2 launch ros2_demo_go2_patrol patrol.launch.py
  ros2 launch ros2_demo_go2_patrol patrol.launch.py headless:=false
  ros2 launch ros2_demo_go2_patrol patrol.launch.py use_rviz:=false
  ROS2_DEMO_SITE=src/ros2_demo_rosdog_bringup/config/site.yaml \
    ros2 launch ros2_demo_go2_patrol patrol.launch.py vendor_launch:=<驱动 launch 路径>
  ros2 launch ros2_demo_go2_patrol patrol.launch.py --show-args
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


def generate_launch_description():
    workspace_root, (site, profile) = _load_site_profile()
    go2_patrol_dir = get_package_share_directory('ros2_demo_go2_patrol')
    go2_mapping_dir = get_package_share_directory('ros2_demo_go2_mapping')
    dock_path = resolve_path(site.dock_yaml, workspace_root)
    dock = load_dock_pose(str(dock_path))
    profile_path = resolve_path(site.robot_profile, workspace_root)
    profile_ref = str(profile_path) if profile_path.is_file() else site.robot_profile
    bringup_path = str(resolve_path(site.bringup_launch, workspace_root))

    world = LaunchConfiguration('world')
    headless = LaunchConfiguration('headless')
    use_rviz = LaunchConfiguration('use_rviz')
    use_sim_time = LaunchConfiguration('use_sim_time')
    map_yaml = LaunchConfiguration('map')
    params_file = LaunchConfiguration('params_file')
    autostart = LaunchConfiguration('autostart')
    use_composition = LaunchConfiguration('use_composition')

    # 第 1 层：仿真或实机 bringup，由 site/profile 的 mode 选择
    if profile.mode == 'sim':
        bringup = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(go2_mapping_dir, 'launch', 'sim.launch.py')),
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

    # 第 2 层：导航层（地图 + AMCL + Nav2）
    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(go2_patrol_dir, 'launch', 'navigation.launch.py')),
        launch_arguments={
            'map': map_yaml,
            'params_file': params_file,
            'use_sim_time': use_sim_time,
            'autostart': autostart,
            'use_composition': use_composition,
            'initial_pose_x': LaunchConfiguration('initial_pose_x'),
            'initial_pose_y': LaunchConfiguration('initial_pose_y'),
            'initial_pose_yaw': LaunchConfiguration('initial_pose_yaw'),
        }.items(),
    )

    rviz_enabled = IfCondition(
        PythonExpression(["'", use_rviz, "'.lower() == 'true'"]))
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', os.path.join(go2_patrol_dir, 'rviz', 'patrol.rviz')],
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
        condition=rviz_enabled,
    )

    # 体检只跑一次：全部通过就退出（退出码 0）；超过 --timeout 秒还没齐就报未通过（退出码 1）
    preflight = Node(
        package='ros2_demo_go2_patrol',
        executable='go2_patrol_preflight',
        output='screen',
        arguments=[
            '--timeout', LaunchConfiguration('check_timeout'),
            '--profile', profile_ref,
        ],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'world',
            default_value=os.path.join(
                go2_mapping_dir, 'worlds', 'factory_20x15.sdf.xacro'),
            description='仿真世界 xacro（仅 mode=sim 时使用；默认：建图包的 20×15 对称厂房）'),
        DeclareLaunchArgument(
            'headless', default_value='false',
            description='true 时不打开 Gazebo 界面（仅仿真）'),
        DeclareLaunchArgument(
            'use_rviz', default_value='true',
            description='是否打开 RViz（巡检视图）'),
        DeclareLaunchArgument(
            'use_sim_time', default_value='true' if profile.use_sim_time else 'false',
            description='仿真设 true（用 /clock）；实机设 false（默认由机器人配置 mode 决定）'),
        DeclareLaunchArgument(
            'map',
            default_value=str(resolve_path(site.map_yaml, workspace_root)),
            description='地图的 yaml 文件（和它的 pgm 放在一起）；默认来自场地配置'),
        DeclareLaunchArgument(
            'params_file',
            default_value=str(resolve_path(site.nav2_params_file, workspace_root)),
            description='Nav2 参数文件；机器人相关值会在启动时被改写'),
        DeclareLaunchArgument(
            'autostart', default_value='true',
            description='自动把 Nav2 的各个节点激活'),
        DeclareLaunchArgument(
            'use_composition', default_value='false',
            description='false = Nav2 每个服务器各是一个进程（macOS 上用这个）；true = 合进一个容器'),
        DeclareLaunchArgument(
            'check_timeout', default_value='90.0',
            description='体检最多等多少秒（首次启动 Gazebo 要加载世界，给足余量）'),
        # 出生点 = 充电点，默认值从场地 dock.yaml 读（唯一出处）。放车位置和 AMCL 初始位姿必须是
        # 同一个位姿，否则机器人一出生在地图里的位置就是错的，巡检第一个目标就会导航失败。
        DeclareLaunchArgument(
            'x_pose', default_value=launch_value(dock['x']),
            description='Go2 出生点的 x（世界坐标；仿真用，默认是充电点）'),
        DeclareLaunchArgument(
            'y_pose', default_value=launch_value(dock['y']),
            description='Go2 出生点的 y（仿真用，默认是充电点）'),
        DeclareLaunchArgument(
            'z_pose', default_value='0.00',
            description='Go2 的 base_footprint 贴地，所以是 0；不要改成别的值'),
        DeclareLaunchArgument(
            'yaw', default_value=launch_value(dock['yaw']),
            description='Go2 出生时的朝向（弧度；仿真用，默认车头朝充电桩）'),
        DeclareLaunchArgument(
            'initial_pose_x', default_value=launch_value(dock['x']),
            description='AMCL 初始位姿的 x（map 坐标系）；默认等于出生点'),
        DeclareLaunchArgument(
            'initial_pose_y', default_value=launch_value(dock['y']),
            description='AMCL 初始位姿的 y（map 坐标系）；默认等于出生点'),
        DeclareLaunchArgument(
            'initial_pose_yaw', default_value=launch_value(dock['yaw']),
            description='AMCL 初始位姿的朝向（弧度）；默认等于出生点'),
        DeclareLaunchArgument(
            'vendor_launch', default_value='',
            description='实机驱动/适配层 launch 路径（仅 mode=real；预留）'),
        DeclareLaunchArgument(
            'urdf_file', default_value='',
            description='实机官方 URDF/xacro 路径（仅 mode=real；预留）'),
        bringup,
        navigation,
        rviz,
        preflight,
    ])
