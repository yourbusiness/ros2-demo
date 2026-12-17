#!/usr/bin/env python3
"""步态动画节点：按机身当前的速度，让 Go2 的四条腿做对角小跑。

订阅 /odom，按 50 Hz 发布 12 个关节的角度目标（std_msgs/Float64）到
/go2/joints/<关节名>/cmd_pos，经桥接送到 Gazebo 的关节控制器。
停车、或者收不到里程计，腿就回到站姿。

这是外观动画，不是靠腿受力行走：机身由隐藏轮子驱动，脚始终不碰地。
角度怎么算在 gait.py 里（纯逻辑，有单元测试）；这个文件只管 ROS 收发。

用法（sim.launch.py 会自动启动，不需要构建）：
  python3 -m ros2_demo_go2_mapping.gait_anim
"""
import sys
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Float64

from ros2_demo_go2_mapping import gait

NODE_NAME = 'go2_gait_anim'
JOINTS = [f'{leg}_{part}_joint' for leg in gait.DIAGONAL for part in ('hip', 'thigh', 'calf')]
STAND_POSE = dict.fromkeys(JOINTS, 0.0)      # 站姿就是关节零位，见 stand_pose.py


def resolve_parameters(**parameter_overrides):
    """合并默认参数和调用方给的参数，先校验再建节点。"""
    parameters = {
        'odom_topic': '/odom',
        'command_prefix': '/go2/joints',
        'publish_rate': 50.0,
        'odom_timeout': 1.0,
    }
    parameters.update(parameter_overrides)
    parameters['publish_rate'] = float(parameters['publish_rate'])
    parameters['odom_timeout'] = float(parameters['odom_timeout'])
    if parameters['publish_rate'] <= 0:
        raise ValueError('publish_rate 必须大于 0')
    if parameters['odom_timeout'] <= 0:
        raise ValueError('odom_timeout 必须大于 0')
    return parameters


class GaitAnim(Node):
    def __init__(self, **parameter_overrides):
        # 先把参数校验完再建节点：校验失败时不会留下建了一半的 ROS 节点
        parameters = resolve_parameters(**parameter_overrides)
        super().__init__(NODE_NAME)
        self.odom_topic = parameters['odom_topic']
        self.odom_timeout = parameters['odom_timeout']
        self.trot = gait.Trot()
        self.linear = 0.0
        self.angular = 0.0
        self.odom_stamp = None
        self.odom_stale_reported = False

        self.joint_publishers = {
            joint: self.create_publisher(
                Float64, f"{parameters['command_prefix']}/{joint}/cmd_pos", 10)
            for joint in JOINTS}
        self.create_subscription(Odometry, self.odom_topic, self._on_odom, 10)
        self.last_tick = time.monotonic()
        self.timer = self.create_timer(1.0 / parameters['publish_rate'], self._tick)
        self.get_logger().info(
            f'步态动画已启动：按 {self.odom_topic} 的速度迈步，'
            f'{self.odom_timeout:g} s 收不到里程计就回到站姿')

    def _on_odom(self, msg: Odometry) -> None:
        self.linear = msg.twist.twist.linear.x
        self.angular = msg.twist.twist.angular.z
        self.odom_stamp = time.monotonic()
        if self.odom_stale_reported:
            self.odom_stale_reported = False
            self.get_logger().info(f'重新收到 {self.odom_topic}，继续迈步')

    def _tick(self) -> None:
        now = time.monotonic()
        dt = min(now - self.last_tick, 0.1)     # 节点被卡住太久时不要一步迈太远
        self.last_tick = now
        linear, angular = self.linear, self.angular
        if self.odom_stamp is None or now - self.odom_stamp > self.odom_timeout:
            linear = angular = 0.0
            if not self.odom_stale_reported:
                self.odom_stale_reported = True
                self.get_logger().warning(
                    f'超过 {self.odom_timeout:g} s 没收到 {self.odom_topic}，腿先回到站姿')
        self.trot.step(dt, linear, angular)
        self._publish(self.trot.targets())

    def _publish(self, targets: dict) -> None:
        for joint, value in targets.items():
            message = Float64()
            message.data = float(value)
            self.joint_publishers[joint].publish(message)

    def stand(self) -> None:
        """退出前连发几条站姿目标，让腿落回站姿。"""
        for _ in range(5):
            self._publish(STAND_POSE)
            time.sleep(0.02)


def main() -> int:
    if not rclpy.ok():          # rclpy 不允许初始化两次
        rclpy.init()
    try:
        node = GaitAnim()
    except ValueError as exc:
        print(f'{NODE_NAME}：参数不合法：{exc}', file=sys.stderr)
        rclpy.try_shutdown()
        return 1
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass        # Ctrl-C，或者 launch 收到 Ctrl-C 后通知本节点退出
    finally:
        # ROS 上下文已经被信号关掉时不能再发消息（发了会报错），只有还活着才让腿回到站姿
        if rclpy.ok():
            node.stand()
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
