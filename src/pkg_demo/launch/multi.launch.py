"""关卡 05：用 launch 文件一键启动多个节点。"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    robot1_ns_arg = DeclareLaunchArgument(
        'robot1_ns', default_value='robot1')
    robot2_ns_arg = DeclareLaunchArgument(
        'robot2_ns', default_value='robot2')

    robot1_ns = LaunchConfiguration('robot1_ns')
    robot2_ns = LaunchConfiguration('robot2_ns')

    # 参数统一从 YAML 读取，必须用安装后的绝对路径
    params_file = os.path.join(
        get_package_share_directory('pkg_demo'), 'config', 'params.yaml')

    param_node = Node(
        package='pkg_demo',
        executable='param_node',
        name='my_param_node',
        parameters=[params_file],
    )
    # 两个节点放进不同命名空间，相对话题 chatter 会展开成
    # /robot1/chatter 和 /robot2/chatter
    talker = Node(
        package='pkg_demo',
        executable='pubsub',
        name='my_talker',
        namespace=robot1_ns,
        parameters=[params_file],
    )
    listener = Node(
        package='pkg_demo',
        executable='pubsub',
        name='my_listener',
        namespace=robot2_ns,
        arguments=['listen'],
        parameters=[params_file],
    )

    return LaunchDescription(
        [robot1_ns_arg, robot2_ns_arg,
         param_node, talker, listener])
