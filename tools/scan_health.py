#!/usr/bin/env python3
"""订阅一帧 /scan，打印雷达健康信息后退出。

用法：
  python3 tools/scan_health.py
  python3 tools/scan_health.py --topic /scan --timeout 5

退出码：
  0 = 在超时内收到一帧，且有有效距离
  1 = 超时未收到，或所有距离都无效
"""

import argparse
import math
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


class ScanHealth(Node):
    def __init__(self, topic: str) -> None:
        super().__init__('scan_health')
        self.message = None
        self.subscription = self.create_subscription(
            LaserScan, topic, self._on_scan, qos_profile_sensor_data)

    def _on_scan(self, msg: LaserScan) -> None:
        self.message = msg


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--topic', default='/scan')
    parser.add_argument('--timeout', type=float, default=5.0)
    args = parser.parse_args(argv)

    rclpy.init(args=[])
    node = ScanHealth(args.topic)
    try:
        deadline = time.monotonic() + args.timeout
        while node.message is None and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        print('用户中断', file=sys.stderr)
        return 1
    finally:
        msg = node.message
        node.destroy_node()
        rclpy.shutdown()

    if msg is None:
        print(f'超时 {args.timeout:.1f}s：没有收到 {args.topic}', file=sys.stderr)
        return 1

    ranges = list(msg.ranges)
    finite = [r for r in ranges if math.isfinite(r)]
    valid = [
        r for r in finite
        if r > 0.0 and msg.range_min <= r <= msg.range_max
    ]

    print(f'frame_id        = {msg.header.frame_id}')
    print(f'points          = {len(ranges)}')
    print(f'finite          = {len(finite)}')
    print(f'valid           = {len(valid)}')
    print(f'range_min/max   = {msg.range_min:.3f} / {msg.range_max:.3f} m')
    if valid:
        print(f'distance min    = {min(valid):.3f} m')
        print(f'distance max    = {max(valid):.3f} m')
        print(f'distance avg    = {sum(valid) / len(valid):.3f} m')
    else:
        print('distance        = 无有效距离（雷达可能全 inf）')
    print(f'angle_min/max   = {msg.angle_min:.3f} / {msg.angle_max:.3f} rad')
    print(f'angle_increment = {msg.angle_increment:.5f} rad')

    return 0 if valid else 1


if __name__ == '__main__':
    sys.exit(main())
