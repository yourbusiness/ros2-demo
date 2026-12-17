"""pre_drive_check 节点的端到端行为。

在同一进程里造齐体检要看的全部数据源（话题、TF、生命周期服务），验证：
  数据齐全时它很快返回 0；SLAM 没激活时它等到超时并返回 1。
需要先 source ROS（00_selftest.sh 会做）。
"""
import threading
import time

import pytest
import rclpy
from geometry_msgs.msg import TransformStamped
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState, LaserScan
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

from ros2_demo_go2_mapping import pre_drive_check
from ros2_demo_go2_mapping.pre_drive_check import run_check

LIFECYCLE_ACTIVE = 3
LIFECYCLE_INACTIVE = 2


class FakeSim(Node):
    """假仿真：按体检要求的频率发布全部数据。slam_state 决定 get_state 的应答。"""

    def __init__(self, slam_state):
        super().__init__('fake_sim_for_pre_drive_check')
        self.slam_state = slam_state
        self.create_service(GetState, '/slam_toolbox/get_state', self._on_get_state)

        latched = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE)
        self.clock_pub = self.create_publisher(Clock, '/clock', 10)
        self.scan_pub = self.create_publisher(LaserScan, '/scan', 10)
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.joint_pub = self.create_publisher(JointState, '/joint_states', 10)
        self.map_pub = self.create_publisher(OccupancyGrid, '/map', latched)
        self.tf_broadcaster = TransformBroadcaster(self)
        # 机器人模型内部的 TF 是静态的，真实环境里由 robot_state_publisher 发在 /tf_static
        self.static_tf_broadcaster = StaticTransformBroadcaster(self)

        self.create_timer(1.0 / 50.0, self._publish_clock)
        self.create_timer(1.0 / 10.0, self._publish_scan)
        self.create_timer(1.0 / 30.0, self._publish_odom)
        self.create_timer(1.0 / 30.0, self._publish_joints)
        self.create_timer(1.0 / 20.0, self._publish_tf)
        self.create_timer(0.5, self._publish_map)

    def _on_get_state(self, request, response):
        response.current_state = State(id=self.slam_state, label='fake')
        return response

    def _publish_clock(self):
        self.clock_pub.publish(Clock(clock=self.get_clock().now().to_msg()))

    def _publish_scan(self):
        msg = LaserScan()
        msg.header.frame_id = 'base_scan'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.angle_min = -3.14159
        msg.angle_max = 3.14159
        msg.range_min = 0.15
        msg.range_max = 25.0
        msg.ranges = [5.0] * 360
        self.scan_pub.publish(msg)

    def _publish_odom(self):
        msg = Odometry()
        msg.header.frame_id = 'odom'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.child_frame_id = 'base_footprint'
        self.odom_pub.publish(msg)

    def _publish_joints(self):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = [f'{leg}_{joint}_joint' for leg in ('FL', 'FR', 'RL', 'RR')
                    for joint in ('hip', 'thigh', 'calf')]
        self.joint_pub.publish(msg)

    def _publish_map(self):
        msg = OccupancyGrid()
        msg.header.frame_id = 'map'
        msg.info.width = 400
        msg.info.height = 300
        msg.info.resolution = 0.05
        self.map_pub.publish(msg)

    def _publish_tf(self):
        stamp = self.get_clock().now().to_msg()
        transforms = []
        for parent, child in (('odom', 'base_footprint'), ('map', 'odom')):
            transform = TransformStamped()
            transform.header.frame_id = parent
            transform.header.stamp = stamp
            transform.child_frame_id = child
            transform.transform.rotation.w = 1.0
            transforms.append(transform)
        self.tf_broadcaster.sendTransform(transforms)

        static_transforms = []
        for parent, child in (('base_footprint', 'base'), ('base', 'base_scan')):
            transform = TransformStamped()
            transform.header.frame_id = parent
            transform.child_frame_id = child
            transform.transform.translation.z = 0.29 if child == 'base' else 0.15
            transform.transform.rotation.w = 1.0
            static_transforms.append(transform)
        self.static_tf_broadcaster.sendTransform(static_transforms)


@pytest.fixture
def fake_sim():
    """起一个后台线程发布假仿真数据；用例结束后停掉。"""
    rclpy.init()
    nodes = []

    def start(slam_state=LIFECYCLE_ACTIVE):
        node = FakeSim(slam_state)
        executor = SingleThreadedExecutor()
        executor.add_node(node)
        thread = threading.Thread(target=executor.spin, daemon=True)
        thread.start()
        nodes.append((node, executor, thread))
        return node

    yield start

    for node, executor, thread in nodes:
        executor.shutdown(timeout_sec=5.0)
        thread.join(timeout=5.0)
        node.destroy_node()
    rclpy.try_shutdown()


def test_returns_zero_when_every_source_is_healthy(fake_sim):
    fake_sim(LIFECYCLE_ACTIVE)

    assert run_check(timeout=40.0) == 0


def test_returns_one_when_slam_is_not_active(fake_sim):
    fake_sim(LIFECYCLE_INACTIVE)
    started = time.monotonic()

    assert run_check(timeout=5.0) == 1

    # 不通过的项不能提前放弃：要等到超时才下结论
    assert time.monotonic() - started >= 5.0


def test_returns_one_when_nothing_is_publishing(fake_sim):
    # 只初始化，不起假仿真：等价于“启动命令敲了但什么都没起来”
    assert run_check(timeout=3.0) == 1


def test_command_line_arguments_ignore_the_ros_args_added_by_launch():
    """launch 启动节点时会在命令行末尾追加 `--ros-args ...`；参数解析必须跳过它，
    否则节点一启动就以退出码 2 退出（2026-12-13 第一次实跑就是这样）。"""
    args = pre_drive_check.parse_args(['--timeout', '12', '--ros-args', '-r', '__node:=pre_drive_check'])

    assert args.timeout == 12
    assert pre_drive_check.parse_args([]).timeout == pre_drive_check.DEFAULT_TIMEOUT_S


def test_real_profile_skips_clock_and_passes_six_items(fake_sim, capsys):
    from pathlib import Path
    real_profile = (Path(__file__).resolve().parents[2] / 'ros2_demo_rosdog_bringup'
                    / 'config' / 'robot.yaml')
    fake_sim(LIFECYCLE_ACTIVE)

    assert run_check(timeout=20.0, profile_ref=str(real_profile)) == 0

    out = capsys.readouterr().out
    assert out.count('[PASS]') == 6 and out.count('[FAIL]') == 0
    assert '仿真时钟' not in out
