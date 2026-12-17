"""方向键遥控：↑↓ 前后、←→ 原地转向，发布 geometry_msgs/Twist 到 cmd_vel。

按住才走：松开后 key_timeout 秒内没有新的按键就发零速度。
空格或其它键停车；Ctrl-C 先发零速度、恢复终端，再退出。

必须在真终端里运行（要从键盘读输入）：
  ros2 run ros2_demo_mapping teleop_arrow --ros-args \
      --params-file "$(ros2 pkg prefix ros2_demo_mapping)/share/ros2_demo_mapping/config/teleop.yaml"

按键解析和速度状态在 arrow_keys.py 里，本文件只负责终端读写和 ROS 发布。
"""
import os
import select
import signal
import sys
import termios
import time
import tty

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node

from ros2_demo_mapping.arrow_keys import ArrowKeyDecoder, TeleopState

EXIT_NO_TTY = 2
EXIT_BAD_PARAMS = 1

HELP = (
    '\n'
    '方向键遥控：↑ 前进  ↓ 后退  ← 左转  → 右转  空格 停  Ctrl-C 退出\n'
    '按住才走，松开后约 {timeout:.1f} s 停车。\n'
)


class ArrowTeleop(Node):
    def __init__(self):
        super().__init__('teleop_arrow')
        linear_speed = self.declare_parameter('linear_speed', 0.25).value
        angular_speed = self.declare_parameter('angular_speed', 0.8).value
        key_timeout = self.declare_parameter('key_timeout', 0.6).value
        publish_rate = self.declare_parameter('publish_rate', 10.0).value

        # publish_rate 不在 TeleopState 里，单独校验
        if publish_rate <= 0:
            raise ValueError(f'publish_rate 必须大于 0，当前 {publish_rate}')
        self.state = TeleopState(linear_speed, angular_speed, key_timeout)
        self.decoder = ArrowKeyDecoder()

        self.publisher = self.create_publisher(Twist, 'cmd_vel', 10)
        self.timer = self.create_timer(1.0 / float(publish_rate), self._tick)
        self.get_logger().info(
            f'方向键遥控已启动：linear {self.state.linear_speed:.2f} m/s，'
            f'angular {self.state.angular_speed:.2f} rad/s，'
            f'松键 {self.state.key_timeout:.1f} s 停车')

    def _tick(self):
        self._read_keys()
        linear, angular = self.state.command(time.monotonic())
        self._publish(linear, angular)

    def _read_keys(self):
        ready, _, _ = select.select([sys.stdin], [], [], 0.0)
        if not ready:
            return
        data = os.read(sys.stdin.fileno(), 64)
        if not data:
            # 标准输入被关闭，不会再有按键：按退出处理
            self.get_logger().warn('标准输入已关闭，遥控退出')
            self.state.quit_requested = True
            return
        now = time.monotonic()
        for action in self.decoder.feed(data):
            self.state.on_action(action, now)

    def _publish(self, linear_x: float, angular_z: float) -> None:
        twist = Twist()
        twist.linear.x = float(linear_x)
        twist.angular.z = float(angular_z)
        self.publisher.publish(twist)

    def publish_stop(self, times: int = 3) -> None:
        """退出前连发几条零速度，确保底盘收到停车。"""
        for _ in range(times):
            self._publish(0.0, 0.0)
            time.sleep(0.05)


def enter_keyboard_mode():
    """关闭回显和行缓冲，让程序逐字节读到按键；返回原来的终端设置。

    用 cbreak 而不是 raw：Ctrl-C 仍然会产生 SIGINT 信号。
    """
    fd = sys.stdin.fileno()
    saved = termios.tcgetattr(fd)
    tty.setcbreak(fd)
    return saved


def restore_terminal(saved) -> None:
    termios.tcsetattr(sys.stdin.fileno(), termios.TCSADRAIN, saved)


def main() -> int:
    if not sys.stdin.isatty():
        print('teleop_arrow：标准输入不是终端，收不到按键。'
              '请在真终端里用 ros2 run 启动，不要放在 launch 或管道里。',
              file=sys.stderr)
        return EXIT_NO_TTY

    rclpy.init()
    try:
        node = ArrowTeleop()
    except ValueError as exc:
        print(f'teleop_arrow：参数不合法：{exc}', file=sys.stderr)
        rclpy.try_shutdown()
        return EXIT_BAD_PARAMS

    print(HELP.format(timeout=node.state.key_timeout), end='', flush=True)

    def on_sigint(signum, frame):
        # 不让 rclpy 直接关闭上下文，否则退出前发不出停车指令
        node.state.quit_requested = True

    signal.signal(signal.SIGINT, on_sigint)
    saved = enter_keyboard_mode()
    try:
        while rclpy.ok() and not node.state.quit_requested:
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        node.publish_stop()
        node.destroy_node()
        restore_terminal(saved)
        rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
