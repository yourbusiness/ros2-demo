"""ROSDog 实机 bringup 模板（预留）。

实机到货后按厂商提供的接口把参数填上即可，不需要改建图/巡检流程：
  - vendor_launch：厂商的底盘/步态/雷达/相机驱动 launch 文件路径（或自己写的适配 launch）；
  - urdf_file：官方 URDF/xacro 路径，提供时启动 robot_state_publisher 发布关节和传感器 TF；
  - robot_profile：默认用本包 config/robot.yaml，和建图/巡检读取的是同一份配置。

当前默认（两个路径都为空）只启动一个空的 LaunchDescription 并打印提示，方便先验证构建和参数，
不会连接/驱动实机。实机运行前请先按 docs/robot/report.md 第 3.2 节盘点话题/TF，再填参数。
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node

from ros2_demo_robot_profile.robot_profile import load_robot_profile


def _driver_condition(substitution):
    return IfCondition(PythonExpression(["'", substitution, "'.strip() != ''"]))


def generate_launch_description():
    pkg_dir = get_package_share_directory('ros2_demo_rosdog_bringup')
    default_profile = os.path.join(pkg_dir, 'config', 'robot.yaml')
    # 读取默认配置只用来确定 use_sim_time 的默认值，不强制参数存在（--show-args 也不执行动作）
    profile = load_robot_profile(default_profile)

    robot_profile = LaunchConfiguration('robot_profile')
    use_sim_time = LaunchConfiguration('use_sim_time')
    vendor_launch = LaunchConfiguration('vendor_launch')
    urdf_file = LaunchConfiguration('urdf_file')

    vendor = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(vendor_launch),
        condition=_driver_condition(vendor_launch),
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'robot_description': Command(['xacro ', urdf_file]),
        }],
        condition=_driver_condition(urdf_file),
    )

    placeholder_note = LogInfo(
        msg='ROSDog bringup 模板：未提供 vendor_launch / urdf_file，当前不会启动实机驱动。'
            '到货验收后按 config/robot.yaml 和 docs/robot/report.md 第 3.2 节填写参数。',
        condition=IfCondition(PythonExpression([
            "'", vendor_launch, "'.strip() == '' and '", urdf_file, "'.strip() == ''"])),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'robot_profile', default_value=default_profile,
            description='机器人配置 YAML；默认是本包的 config/robot.yaml'),
        DeclareLaunchArgument(
            'use_sim_time', default_value='true' if profile.use_sim_time else 'false',
            description='实机为 false（使用系统时钟）'),
        DeclareLaunchArgument(
            'vendor_launch', default_value='',
            description='厂商/适配层驱动 launch 文件（底盘、雷达、相机、里程计、TF）；实机验收后填写'),
        DeclareLaunchArgument(
            'urdf_file', default_value='',
            description='官方 URDF/xacro 路径；提供时启动 robot_state_publisher'),
        placeholder_note,
        vendor,
        robot_state_publisher,
    ])
