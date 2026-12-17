"""Run one vendor robot in Gazebo Harmonic with position-controlled joints."""
import os
import tempfile

import yaml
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
from launch.substitutions import Command, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def _setup(context):
    robot = LaunchConfiguration('robot').perform(context)
    desc = get_package_share_directory('ros2_demo_description')
    with open(os.path.join(desc, 'config', 'robots.yaml')) as stream:
        manifest = yaml.safe_load(stream)
    if robot not in manifest:
        raise RuntimeError(
            f'robot must be one of {sorted(manifest)}, got {robot!r}')

    settings = manifest[robot]
    model = os.path.join(desc, settings['model'])
    world = LaunchConfiguration('world').perform(context)
    for path in (model, world):
        if not os.path.isfile(path):
            raise RuntimeError(f'required file does not exist: {path}')

    z_pose = (LaunchConfiguration('z_pose').perform(context)
              or str(settings['spawn_z']))
    fd, world_sdf = tempfile.mkstemp(
        prefix=f'ros2_demo_{robot}_', suffix='.sdf')
    os.close(fd)

    headless = LaunchConfiguration('headless')
    expand = ExecuteProcess(
        cmd=['xacro', '-o', world_sdf, ['headless:=', headless], world],
        output='screen',
    )
    description_cmd = ['xacro ', model, f' robot_namespace:={robot}']
    if robot == 'tron1':
        fixed = LaunchConfiguration('fixed_base').perform(context)
        description_cmd.append(
            f" fixed_base:={fixed or settings['fixed_base']}")
    description = Command(description_cmd)

    rsp = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        namespace=robot,
        output='screen',
        parameters=[{
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'robot_description': description,
        }],
        remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')],
    )
    spawn = Node(
        package='ros_gz_sim',
        executable='create',
        namespace=robot,
        output='screen',
        arguments=[
            '-topic', 'robot_description',
            '-name', robot,
            '-allow_renaming', 'false',
            '-x', LaunchConfiguration('x_pose'),
            '-y', LaunchConfiguration('y_pose'),
            '-z', z_pose,
            '-Y', LaunchConfiguration('yaw'),
        ],
    )
    gz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ros2_demo_bringup'),
            'launch', 'gz_split.launch.py')),
        launch_arguments={
            'world': world_sdf,
            'gui': PythonExpression([
                "'false' if '", headless,
                "'.lower() == 'true' else 'true'"]),
        }.items(),
    )
    bridge_arguments = [
        '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
        f'/{robot}/imu/data@sensor_msgs/msg/Imu[gz.msgs.IMU',
        f'/{robot}/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model',
    ]
    bridge_arguments.extend(
        f'/{robot}/joints/{joint}/cmd_pos@std_msgs/msg/Float64]gz.msgs.Double'
        for joint in settings['joints'])
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        output='screen',
        arguments=bridge_arguments,
    )
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        namespace=robot,
        output='screen',
        arguments=['-f', settings['base_link']],
        parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}],
        condition=IfCondition(PythonExpression([
            "'", LaunchConfiguration('use_rviz'), "'.lower() == 'true'"])),
    )

    def cleanup(_):
        if os.path.exists(world_sdf):
            os.remove(world_sdf)
        return []

    return [
        expand,
        RegisterEventHandler(OnProcessExit(
            target_action=expand,
            on_exit=[gz, rsp, spawn, bridge, rviz],
        )),
        RegisterEventHandler(OnShutdown(
            on_shutdown=[OpaqueFunction(function=cleanup)])),
    ]


def generate_launch_description():
    bringup = get_package_share_directory('ros2_demo_bringup')
    return LaunchDescription([
        DeclareLaunchArgument('robot', default_value='go2'),
        DeclareLaunchArgument('world', default_value=os.path.join(
            bringup, 'worlds', 'factory_12x10.sdf.xacro')),
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('use_rviz', default_value='false'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('x_pose', default_value='0.0'),
        DeclareLaunchArgument('y_pose', default_value='0.0'),
        DeclareLaunchArgument(
            'z_pose', default_value='',
            description='Empty: use the selected robot spawn_z in robots.yaml'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        DeclareLaunchArgument(
            'fixed_base', default_value='',
            description='TRON1 only; empty: use robots.yaml default'),
        OpaqueFunction(function=_setup),
    ])
