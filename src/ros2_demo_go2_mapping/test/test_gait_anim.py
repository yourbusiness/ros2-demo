"""gait_anim 节点的行为清单：按里程计速度让腿迈步，停车和收不到里程计时回到站姿。

节点发布 12 个关节的角度目标（std_msgs/Float64），经桥接送到 Gazebo 的关节控制器。
测试里用另一个节点发 /odom、收关节目标；两个节点要等 DDS 发现之后才通，所以每一步都按状态轮询，不卡固定时间。
"""
import time

import pytest
import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Float64

from ros2_demo_go2_mapping import gait, gait_anim

LEGS = ('FL', 'FR', 'RL', 'RR')
ODOM_TIMEOUT = 0.4
WAIT_S = 6.0          # 等某个条件成立最多等多久（DDS 发现在这台机器上约 1 秒，留足余量）


@pytest.fixture(scope='module', autouse=True)
def ros_context():
    """整个模块只初始化一次 rclpy。"""
    rclpy.init()
    yield
    rclpy.try_shutdown()


class Harness:
    """一个发 /odom 的驱动节点 + 被测节点，并把被测节点发出的 12 路关节目标收下来。"""

    def __init__(self):
        self.driver = Node('gait_anim_test_driver')
        self.odom_pub = self.driver.create_publisher(Odometry, '/odom', 10)
        self.received = {joint: [] for joint in gait_anim.JOINTS}
        self.subscriptions = [
            self.driver.create_subscription(
                Float64, f'/go2/joints/{joint}/cmd_pos',
                (lambda joint: lambda msg: self.received[joint].append(msg.data))(joint), 10)
            for joint in gait_anim.JOINTS]
        self.node = gait_anim.GaitAnim(odom_timeout=ODOM_TIMEOUT)
        self.message = Odometry()

    def pump(self, seconds):
        """两个节点都转：被测节点靠定时器发关节目标，驱动节点负责收。"""
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.0)
            rclpy.spin_once(self.driver, timeout_sec=0.0)
            time.sleep(0.002)

    def pump_driver(self, seconds):
        """只转接收端：模拟“节点已经不再被调度”时（比如退出流程里）把最后几条消息送达。"""
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self.driver, timeout_sec=0.01)

    def wait_until(self, condition):
        """边发 /odom 边收，直到条件成立；超时返回 False。"""
        end = time.monotonic() + WAIT_S
        while time.monotonic() < end:
            self.odom_pub.publish(self.message)
            self.pump(0.05)
            if condition():
                return True
        return False

    def drive(self, linear, angular=0.0, seconds=1.0):
        """按 20 Hz 发 /odom，持续 seconds 秒。"""
        self.message.twist.twist.linear.x = linear
        self.message.twist.twist.angular.z = angular
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.odom_pub.publish(self.message)
            self.pump(0.05)

    def latest(self):
        return {joint: values[-1] for joint, values in self.received.items() if values}

    def clear(self):
        for values in self.received.values():
            values.clear()

    def close(self):
        for subscription in self.subscriptions:
            self.driver.destroy_subscription(subscription)
        self.node.destroy_node()
        self.driver.destroy_node()


@pytest.fixture
def harness():
    unit = Harness()
    # 先等到收得到关节目标为止：说明两边的订阅都已经被发现
    assert unit.wait_until(lambda: bool(unit.received['FL_thigh_joint'])), '节点之间没有建立起连接'
    yield unit
    unit.close()


def test_publishes_targets_for_exactly_the_twelve_leg_joints(harness):
    assert sorted(harness.node.joint_publishers) == sorted(
        f'{leg}_{part}_joint' for leg in LEGS for part in ('hip', 'thigh', 'calf'))


def test_legs_stay_in_the_stand_pose_while_the_robot_is_still(harness):
    harness.clear()
    harness.drive(0.0, seconds=0.6)

    assert max(abs(value) for values in harness.received.values() for value in values) < 1e-6


def test_legs_step_in_diagonal_pairs_while_moving(harness):
    harness.clear()
    harness.drive(0.25, seconds=1.2)

    thigh = {leg: harness.received[f'{leg}_thigh_joint'] for leg in LEGS}
    for leg in LEGS:
        assert thigh[leg], f'{leg} 没有收到关节目标'
        assert max(thigh[leg]) > 0.02, f'{leg} 的大腿没有迈步'
        assert min(thigh[leg]) < -0.02, f'{leg} 的大腿只往一个方向摆'
    # 对角的两条腿同相位，另一组反相位：看 FL 和 FR 符号相反的采样占多少
    paired = [(a, b) for a, b in zip(thigh['FL'], thigh['FR']) if abs(a) > 0.01 and abs(b) > 0.01]
    assert paired, '两条腿没有同时离开站姿的时刻'
    assert sum(a * b < 0 for a, b in paired) / len(paired) > 0.85, 'FL 和 FR 应该大致反相'
    assert all(value == 0.0 for leg in LEGS for value in harness.received[f'{leg}_hip_joint'])
    # 关节目标始终在限位以内
    for leg in LEGS:
        assert all(gait.THIGH_LIMITS[0] < value < gait.THIGH_LIMITS[1] for value in thigh[leg])
        assert all(gait.CALF_LIMITS[0] < value < gait.CALF_LIMITS[1]
                   for value in harness.received[f'{leg}_calf_joint'])


def test_legs_return_to_the_stand_pose_when_odometry_stops_arriving(harness):
    harness.drive(0.25, seconds=1.0)
    harness.clear()
    # 不再发 /odom：超过 odom_timeout 之后节点按“没在走”处理，再过过渡时间回到站姿
    end = time.monotonic() + ODOM_TIMEOUT + gait.BLEND_TIME + WAIT_S
    settled = False
    while time.monotonic() < end and not settled:
        harness.pump(0.05)
        latest = harness.latest()
        settled = len(latest) == 12 and max(abs(value) for value in latest.values()) < 1e-6
    latest = harness.latest()

    assert settled, f'腿没有回到站姿：{latest}'
    assert len(latest) == 12


@pytest.mark.parametrize('name, value', [('publish_rate', 0.0), ('odom_timeout', -1.0)])
def test_invalid_parameters_are_rejected_before_any_node_is_created(name, value):
    with pytest.raises(ValueError, match=name):
        gait_anim.GaitAnim(**{name: value})


def test_shutdown_command_publishes_the_stand_pose(harness, monkeypatch):
    monkeypatch.setattr(gait_anim.time, 'sleep', lambda _seconds: None)
    harness.drive(0.25, seconds=1.0)
    harness.clear()

    # 退出流程里 stand() 之后节点就不再被调度了，所以这里只转接收端
    harness.node.stand()
    harness.pump_driver(0.3)

    assert len(harness.received['FL_thigh_joint']) >= 5
    assert max(abs(value) for values in harness.received.values() for value in values) < 1e-6


def test_main_survives_the_shutdown_signal_that_launch_sends(monkeypatch):
    """launch 按 Ctrl-C 时 ROS 上下文先被信号关掉，spin 抛 ExternalShutdownException。
    main 不能因此报错退出（2026-12-14 第一次进仿真就是这样以退出码 1 死在收尾阶段的）。
    这个用例会关掉整个模块的 rclpy，所以放在最后。"""
    created = []

    def fake_spin(node):
        created.append(node)
        raise ExternalShutdownException()

    monkeypatch.setattr(gait_anim.rclpy, 'spin', fake_spin)

    assert gait_anim.main() == 0

    assert len(created) == 1
    assert not rclpy.ok(), 'main 返回后 rclpy 应该已经关掉'
