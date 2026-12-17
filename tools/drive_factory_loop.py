#!/usr/bin/env python3
"""按 odom 反馈走一遍厂房建图路线（可选，替代手工遥控）。

用法：
  python3 tools/drive_factory_loop.py
  python3 tools/drive_factory_loop.py --route tools/factory_loop.yaml

它只发布 /cmd_vel，读取 /odom；不依赖 Nav2，适合关卡 09 建图自测。
路线和速度都在 tools/factory_loop.yaml 里，不硬编码在代码中。
"""

import argparse
import math
import sys
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
import yaml

DEFAULT_ROUTE = Path(__file__).resolve().with_name('factory_loop.yaml')


def normalize_angle(angle: float) -> float:
    """把角度归一化到 [-pi, pi]。"""
    return math.atan2(math.sin(angle), math.cos(angle))


def yaw_from_quaternion(q) -> float:
    siny = 2.0 * (q.w * q.z + q.x * q.y)
    cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny, cosy)


def load_route(path: Path):
    data = yaml.safe_load(path.read_text(encoding='utf-8'))
    if not isinstance(data, dict):
        raise ValueError(f'{path} 顶层必须是映射')
    segments = data.get('segments')
    if not isinstance(segments, list) or not segments:
        raise ValueError(f'{path} 的 segments 必须是非空列表')
    for index, seg in enumerate(segments):
        if not isinstance(seg, dict) or seg.get('type') not in (
                'drive_x', 'drive_y', 'turn'):
            raise ValueError(f'{path} 第 {index + 1} 段 type 不合法')
        if 'target' not in seg:
            raise ValueError(f'{path} 第 {index + 1} 段缺少 target')
    return data


class FactoryLoopDriver(Node):
    def __init__(self, route: dict, odom_topic: str, cmd_topic: str) -> None:
        super().__init__('factory_loop_driver')
        self.linear_speed = float(route.get('linear_speed', 0.15))
        self.angular_speed = float(route.get('angular_speed', 0.5))
        self.heading_tolerance = float(
            route.get('heading_tolerance', 0.08))
        self.segment_timeout = float(route.get('segment_timeout', 180.0))
        self.odom_timeout = float(route.get('odom_timeout', 15.0))
        self.segments = route['segments']

        self.pose = None
        self.segment_index = 0
        self.segment_started = None
        self.started_at = time.monotonic()
        self.done = False
        self.failed = False

        self.publisher = self.create_publisher(Twist, cmd_topic, 10)
        self.subscription = self.create_subscription(
            Odometry, odom_topic, self._on_odom, 10)
        self.timer = self.create_timer(0.1, self._tick)

    def _on_odom(self, msg: Odometry) -> None:
        self.pose = msg.pose.pose

    def _publish(self, linear_x: float, angular_z: float) -> None:
        msg = Twist()
        msg.linear.x = float(linear_x)
        msg.angular.z = float(angular_z)
        self.publisher.publish(msg)

    def _stop(self) -> None:
        self._publish(0.0, 0.0)

    def _finish(self, failed: bool, reason: str) -> None:
        self._stop()
        if failed:
            self.get_logger().error(reason)
        else:
            self.get_logger().info(reason)
        self.failed = failed
        self.done = True

    def _tick(self) -> None:
        if self.done:
            return

        if self.pose is None:
            if time.monotonic() - self.started_at > self.odom_timeout:
                self._finish(True, f'等待 odom 超过 {self.odom_timeout:.0f}s')
            return

        if self.segment_index >= len(self.segments):
            self._finish(False, '建图路线完成，已停车')
            return

        if self.segment_started is None:
            self.segment_started = time.monotonic()
            seg = self.segments[self.segment_index]
            self.get_logger().info(
                f'第 {self.segment_index + 1}/{len(self.segments)} 段: {seg}')

        if time.monotonic() - self.segment_started > self.segment_timeout:
            self._finish(
                True,
                f'第 {self.segment_index + 1} 段超时 '
                f'({self.segment_timeout:.0f}s)，已停车')
            return

        seg = self.segments[self.segment_index]
        x = self.pose.position.x
        y = self.pose.position.y
        yaw = yaw_from_quaternion(self.pose.orientation)
        kind = seg['type']
        target = float(seg['target'])

        if kind == 'turn':
            error = normalize_angle(target - yaw)
            if abs(error) < self.heading_tolerance:
                self.get_logger().info(
                    f'转向完成: yaw={yaw:.2f} -> {target:.2f}')
                self._advance()
                return
            angular = max(-self.angular_speed,
                          min(self.angular_speed, 2.0 * error))
            self._publish(0.0, angular)
            return

        heading = float(seg.get('heading', 0.0))
        heading_error = normalize_angle(heading - yaw)
        if kind == 'drive_x':
            direction = math.cos(heading)
            reached = x >= target if direction >= 0 else x <= target
        else:
            direction = math.sin(heading)
            reached = y >= target if direction >= 0 else y <= target

        if reached:
            self.get_logger().info(
                f'到达目标: x={x:.2f} y={y:.2f} target={target:.2f}')
            self._advance()
            return

        # 航向偏了就原地修正，偏得不多才前进。
        if abs(heading_error) > 0.30:
            angular = max(-self.angular_speed,
                          min(self.angular_speed, 2.0 * heading_error))
            self._publish(0.0, angular)
        else:
            angular = max(-self.angular_speed,
                          min(self.angular_speed, 1.5 * heading_error))
            self._publish(self.linear_speed, angular)

    def _advance(self) -> None:
        self._stop()
        self.segment_index += 1
        self.segment_started = None
        if self.segment_index >= len(self.segments):
            self._finish(False, '建图路线完成，已停车')

    def publish_stop_repeatedly(self, times: int = 5) -> None:
        for _ in range(times):
            self._stop()
            time.sleep(0.1)


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--route', type=Path, default=DEFAULT_ROUTE)
    parser.add_argument('--odom-topic', default='/odom')
    parser.add_argument('--cmd-topic', default='/cmd_vel')
    args = parser.parse_args(argv)

    try:
        route = load_route(args.route)
    except (OSError, ValueError) as exc:
        print(f'读取路线失败: {exc}', file=sys.stderr)
        return 2

    rclpy.init(args=[])
    node = FactoryLoopDriver(route, args.odom_topic, args.cmd_topic)
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        node.get_logger().info('用户中断，停车')
        node.failed = True
    finally:
        node.publish_stop_repeatedly()
        node.destroy_node()
        rclpy.shutdown()

    return 1 if node.failed else 0


if __name__ == '__main__':
    sys.exit(main())
