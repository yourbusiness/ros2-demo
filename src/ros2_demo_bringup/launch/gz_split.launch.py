"""Run Gazebo Sim as separate server (-s) and GUI (-g) processes.

On macOS, Gazebo Harmonic is reliable only when the server and the GUI run
in two processes; nav2_bringup's tb3_simulation_launch.py does the same.
This launch turns the two-terminal workflow (`gz sim -s` / `gz sim -g`)
into a single command and can optionally spawn one model once the world
is up, from an SDF file, an inline SDF string, or a topic that carries the
robot description (for example `robot_description`).

Examples:
  ros2 launch ros2_demo_bringup gz_split.launch.py
  ros2 launch ros2_demo_bringup gz_split.launch.py gui:=false
  ros2 launch ros2_demo_bringup gz_split.launch.py \\
      model_string:='<sdf version="1.9">...</sdf>' entity_name:=test_box
  ros2 launch ros2_demo_bringup gz_split.launch.py \\
      model_topic:=robot_description entity_name:=my_robot

Note: `model_string` must not contain single quotes (the launch condition
is a Python expression); use double quotes inside the XML.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    world = LaunchConfiguration('world')
    gui = LaunchConfiguration('gui')
    verbose = LaunchConfiguration('verbose')
    entity_name = LaunchConfiguration('entity_name')
    model_file = LaunchConfiguration('model_file')
    model_string = LaunchConfiguration('model_string')
    model_topic = LaunchConfiguration('model_topic')
    x = LaunchConfiguration('x')
    y = LaunchConfiguration('y')
    z = LaunchConfiguration('z')
    yaw = LaunchConfiguration('yaw')

    def is_set(value):
        return IfCondition(PythonExpression(["'", value, "' != ''"]))

    def spawn(source_args, condition):
        return Node(
            package='ros_gz_sim',
            executable='create',
            output='screen',
            condition=condition,
            arguments=[
                *source_args,
                '-name', entity_name,
                '-allow_renaming', 'true',
                '-x', x, '-y', y, '-z', z, '-Y', yaw,
            ],
        )

    gz_server = ExecuteProcess(
        cmd=['gz', 'sim', '-r', '-s', '-v', verbose, world],
        name='gz_server',
        output='screen',
    )
    # 接受 true/True/false/False 四种写法；不能直接 IfCondition(gui)，
    # 否则字符串 "false" 会被当成 Python 代码执行，报 name 'false' is not defined。
    gui_enabled = IfCondition(
        PythonExpression(["'", gui, "'.lower() == 'true'"]))

    gz_gui = ExecuteProcess(
        cmd=['gz', 'sim', '-g', '-v', verbose],
        name='gz_gui',
        output='screen',
        condition=gui_enabled,
    )

    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='empty.sdf',
                              description='World file (SDF) passed to the server'),
        DeclareLaunchArgument('gui', default_value='true',
                              description='Start the gz GUI client in a second process'),
        DeclareLaunchArgument('verbose', default_value='3',
                              description='gz verbosiness level'),
        DeclareLaunchArgument('entity_name', default_value='model',
                              description='Name given to the spawned entity'),
        DeclareLaunchArgument('model_file', default_value='',
                              description='SDF file to spawn (empty: none)'),
        DeclareLaunchArgument('model_string', default_value='',
                              description='Inline SDF to spawn (empty: none)'),
        DeclareLaunchArgument('model_topic', default_value='',
                              description='Topic carrying the SDF to spawn, e.g. robot_description'),
        DeclareLaunchArgument('x', default_value='0.0'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('z', default_value='0.0'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        gz_server,
        gz_gui,
        spawn(['-file', model_file], is_set(model_file)),
        spawn(['-string', model_string], is_set(model_string)),
        spawn(['-topic', model_topic], is_set(model_topic)),
    ])
