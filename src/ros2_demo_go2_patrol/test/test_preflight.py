"""巡检前体检的端到端行为。

在同一进程里造齐体检要看的全部数据源（话题、TF、生命周期服务、动作服务器），验证：
数据齐全时很快返回 0；缺任何一项就等到超时并返回 1，只有缺的那一项（AMCL 缺失时 TF 也会缺）是 [FAIL]。
定位（AMCL）按 map→base_footprint 的 TF 判定，不依赖只在激活/移动时才发一次的 /amcl_pose。
生命周期节点在启动过程中状态会变化：先 inactive 后 active，体检要能等到它变 active。
需要先 source ROS（00_selftest.sh 会做）。
"""
from functools import partial
import threading
import time

import pytest
import rclpy
from action_msgs.srv import CancelGoal
from geometry_msgs.msg import TransformStamped
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Image, JointState, LaserScan
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

from ros2_demo_go2_patrol import patrol_preflight
from ros2_demo_go2_patrol.patrol_config import load_patrol_config
from ros2_demo_go2_patrol.patrol_preflight import EXIT_FAIL, EXIT_OK, parse_args, report, run_check
from ros2_demo_go2_patrol.patrol_preflight import (
    NAV2_LIFECYCLE_NODES,
    PatrolPreflight,
)

LIFECYCLE_ACTIVE = 3
LIFECYCLE_INACTIVE = 2
CHECK_NAMES = ('仿真时钟', '激光雷达', '里程计', '关节状态', 'TF', '地图',
               '相机', '定位（AMCL）', 'Nav2 生命周期', 'Nav2 动作服务器')


def pass_count(output: str) -> int:
    """体检输出里以 [PASS] 开头的行数（总结行里也会提到 [FAIL] 三个字，所以只数行首）。"""
    return sum(line.startswith('[PASS]') for line in output.splitlines())


def fail_count(output: str) -> int:
    return sum(line.startswith('[FAIL]') for line in output.splitlines())


class FakeNavStack(Node):
    """假导航栈：按体检要求的频率发布全部数据；哪一项关掉，对应的检查就应该失败。"""

    def __init__(self, camera=True, amcl=True, action_server=True, lifecycle_states=None):
        super().__init__('fake_nav_stack_for_preflight')
        self.lifecycle = dict.fromkeys(NAV2_LIFECYCLE_NODES, LIFECYCLE_ACTIVE)
        self.lifecycle.update(lifecycle_states or {})
        for name in NAV2_LIFECYCLE_NODES:
            self.create_service(GetState, f'/{name}/get_state', partial(self._on_get_state, name))
        self.action_server = (
            ActionServer(self, NavigateToPose, '/navigate_to_pose', self._execute)
            if action_server else None)

        latched = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE)
        self.clock_pub = self.create_publisher(Clock, '/clock', 10)
        self.scan_pub = self.create_publisher(LaserScan, '/scan', 10)
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.joint_pub = self.create_publisher(JointState, '/joint_states', 10)
        self.map_pub = self.create_publisher(OccupancyGrid, '/map', latched)
        self.image_pub = self.create_publisher(Image, patrol_preflight.CAMERA_TOPIC, 10)
        self.tf_broadcaster = TransformBroadcaster(self)
        self.static_tf_broadcaster = StaticTransformBroadcaster(self)

        self.camera, self.amcl = camera, amcl
        self.create_timer(1.0 / 50.0, self._publish_clock)
        self.create_timer(1.0 / 10.0, self._publish_scan)
        self.create_timer(1.0 / 30.0, self._publish_odom)
        self.create_timer(1.0 / 30.0, self._publish_joints)
        self.create_timer(0.5, self._publish_map)
        self.create_timer(1.0 / 5.0, self._publish_image)
        self.create_timer(1.0 / 20.0, self._publish_tf)

    def _on_get_state(self, name, request, response):
        response.current_state = State(id=self.lifecycle[name], label='fake')
        return response

    def shutdown(self) -> None:
        """先显式销毁动作服务器，再让调用方销毁节点。

        实测（Jazzy + CycloneDDS）：只调用 destroy_node() 时动作服务器的实体不会释放，节点在 ROS 图里还在，
        后面的用例会看到一个“可用”的假动作服务器。
        """
        if self.action_server is not None:
            self.action_server.destroy()
            self.action_server = None

    def _execute(self, goal_handle):
        goal_handle.succeed()
        return NavigateToPose.Result()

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

    def _publish_image(self):
        if not self.camera:
            return
        self.image_pub.publish(Image(width=4, height=3, encoding='rgb8', step=12, data=b'\x00' * 36))

    def _publish_tf(self):
        stamp = self.get_clock().now().to_msg()
        transforms = []
        pairs = [('odom', 'base_footprint')]
        if self.amcl:
            pairs.append(('map', 'odom'))       # AMCL 发 map→odom
        for parent, child in pairs:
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


class GraphProbe(Node):
    """留在默认上下文里的一个节点，用来确认假节点真的从 ROS 图里消失了（图的更新是异步的）。"""

    def __init__(self) -> None:
        super().__init__('preflight_test_graph_probe')

    def fake_nodes_in_graph(self) -> list:
        return sorted(name for name, _namespace in self.get_node_names_and_namespaces()
                      if name == 'fake_nav_stack_for_preflight')


@pytest.fixture(scope='module')
def probe():
    rclpy.init()
    node = GraphProbe()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    yield node
    executor.shutdown(timeout_sec=5.0)
    thread.join(timeout=5.0)
    node.destroy_node()
    rclpy.try_shutdown()


@pytest.fixture
def stack(probe):
    """起一个后台线程发布假导航栈的数据；用例结束后停掉，并等它从 ROS 图里消失。"""
    started = []

    def start(**options):
        node = FakeNavStack(**options)
        executor = SingleThreadedExecutor()
        executor.add_node(node)
        thread = threading.Thread(target=executor.spin, daemon=True)
        thread.start()
        started.append((node, executor, thread))
        return node

    yield start

    for node, executor, thread in started:
        node.shutdown()
        executor.shutdown(timeout_sec=5.0)
        thread.join(timeout=5.0)
        node.destroy_node()
    deadline = time.monotonic() + 10.0
    while probe.fake_nodes_in_graph() and time.monotonic() < deadline:
        time.sleep(0.05)
    assert probe.fake_nodes_in_graph() == [], '假节点没有从 ROS 图里消失，后面的用例会被它干扰'


def test_everything_healthy_passes_all_ten_items_quickly(stack, capsys):
    stack()
    started = time.monotonic()

    assert run_check(timeout=40.0) == EXIT_OK

    assert time.monotonic() - started < 30.0      # 全部通过就立刻返回，不会等满超时
    out = capsys.readouterr().out
    assert pass_count(out) == 10 and fail_count(out) == 0
    for name in CHECK_NAMES:
        assert f'[PASS] {name}：' in out, name
    assert '巡检体检通过' in out and '10 项全部正常' in out
    assert '12 个节点都是 active' in out
    assert '/navigate_to_pose 可用' in out


@pytest.mark.parametrize('options, failing_items', [
    ({'camera': False}, ('相机',)),
    ({'amcl': False}, ('TF', '定位（AMCL）')),      # 没有 AMCL 的 map→odom，TF 和定位都拿不到位姿
    ({'action_server': False}, ('Nav2 动作服务器',)),
    ({'lifecycle_states': {'planner_server': LIFECYCLE_INACTIVE}}, ('Nav2 生命周期',)),
])
def test_missing_source_fails_exactly_the_affected_items(stack, capsys, options, failing_items):
    stack(**options)

    assert run_check(timeout=4.0) == EXIT_FAIL

    out = capsys.readouterr().out
    assert pass_count(out) == 10 - len(failing_items)
    assert fail_count(out) == len(failing_items)
    for item in failing_items:
        assert f'[FAIL] {item}：' in out, item
    assert '巡检体检未通过' in out and f'{len(failing_items)} 项没过' in out


def test_lifecycle_node_that_becomes_active_later_is_requeried(stack, capsys):
    node = stack(lifecycle_states={'planner_server': LIFECYCLE_INACTIVE})

    def activate_later():
        time.sleep(0.5)
        node.lifecycle['planner_server'] = LIFECYCLE_ACTIVE

    threading.Thread(target=activate_later, daemon=True).start()

    assert run_check(timeout=10.0) == EXIT_OK

    out = capsys.readouterr().out
    assert pass_count(out) == 10 and fail_count(out) == 0
    assert '12 个节点都是 active' in out


def test_inactive_lifecycle_node_is_named_with_its_state(stack, capsys):
    stack(lifecycle_states={'planner_server': LIFECYCLE_INACTIVE})

    assert run_check(timeout=4.0) == EXIT_FAIL

    out = capsys.readouterr().out
    line = next(item for item in out.splitlines() if '[FAIL] Nav2 生命周期' in item)
    assert 'planner_server' in line and 'inactive' in line


def test_nothing_running_waits_for_the_full_timeout_and_fails_every_item(stack, capsys):
    # 只初始化，不起假导航栈：等价于“启动命令敲了但什么都没起来”
    started = time.monotonic()

    assert run_check(timeout=2.0) == EXIT_FAIL

    assert time.monotonic() - started >= 2.0     # 不通过的项不能提前放弃
    out = capsys.readouterr().out
    assert fail_count(out) == 10 and pass_count(out) == 0


def test_command_line_arguments_ignore_the_ros_args_added_by_launch():
    """launch 启动节点时会在命令行末尾追加 `--ros-args ...`；参数解析必须跳过它，否则节点一启动就退出码 2。"""
    args = parse_args(['--timeout', '12', '--ros-args', '-r', '__node:=preflight'])

    assert args.timeout == 12
    assert parse_args([]).timeout == patrol_preflight.DEFAULT_TIMEOUT_S


def test_non_positive_timeout_is_rejected(capsys):
    assert patrol_preflight.main(['--timeout', '0']) == EXIT_FAIL
    assert '必须大于 0' in capsys.readouterr().err


def test_report_wording_distinguishes_pass_and_fail():
    passed = patrol_preflight.check_rules.CheckResult('甲', True, 'ok')
    failed = patrol_preflight.check_rules.CheckResult('乙', False, '原因')

    ok, lines = report([passed, passed], 1.234, 90.0)
    assert ok and lines[0] == '---------------- 巡检前体检 ----------------'
    assert lines[1] == '[PASS] 甲：ok'
    assert lines[-1] == '巡检体检通过（用时 1.2 s）：2 项全部正常，可以开始巡检了'

    ok, lines = report([passed, failed], 90.0, 90.0)
    assert not ok and lines[2] == '[FAIL] 乙：原因'
    assert '巡检体检未通过' in lines[-1] and '1 项没过' in lines[-1]


def test_preflight_checks_twelve_lifecycle_nodes_including_the_ones_patrol_needs():
    for name in ('map_server', 'amcl', 'controller_server', 'planner_server',
                 'behavior_server', 'bt_navigator', 'velocity_smoother'):
        assert name in NAV2_LIFECYCLE_NODES
    assert len(NAV2_LIFECYCLE_NODES) == 12


def test_preflight_checks_the_camera_topic_from_the_patrol_config():
    from pathlib import Path
    config = load_patrol_config(Path(__file__).resolve().parents[1] / 'config' / 'go2_factory_20x15.yaml')

    assert patrol_preflight.CAMERA_TOPIC == config.robot.camera_topic


def test_real_robot_profile_skips_clock_and_uses_its_lifecycle_nodes(stack, capsys):
    from pathlib import Path
    real_profile = (Path(__file__).resolve().parents[2] / 'ros2_demo_rosdog_bringup'
                    / 'config' / 'robot.yaml')
    stack()

    assert run_check(timeout=20.0, profile_ref=str(real_profile)) == EXIT_OK

    out = capsys.readouterr().out
    assert '仿真时钟' not in out
    assert pass_count(out) == 9 and fail_count(out) == 0
    assert '10 个节点都是 active' in out
