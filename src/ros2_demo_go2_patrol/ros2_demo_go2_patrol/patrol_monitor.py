"""巡检监控（只读）：把每一条巡检事件打印成一行，并定时打印机器人在地图里的位姿和进度。

  ros2 run ros2_demo_go2_patrol go2_patrol_monitor
  ros2 run ros2_demo_go2_patrol go2_patrol_monitor --interval 1
  ros2 run ros2_demo_go2_patrol go2_patrol_monitor --profile <机器人 yaml>

只订阅巡检事件和 TF，没有任何发布器、服务或动作客户端，不发任何指令。Ctrl-C 退出。
位姿在执行器线程的定时器里查（tf2 缓冲不加锁，不能和监听回调并发）。
"""
import argparse
from dataclasses import dataclass
import json
import math
import os
import sys

import rclpy
import rclpy.utilities
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

from ros2_demo_go2_patrol.reporting import (
    EVENT_TOPIC,
    format_event,
    wall_clock,
    yaw_from_quaternion,
)
from ros2_demo_robot_profile.robot_profile import (
    ProfileConfigError,
    resolve_robot_profile,
)

DEFAULT_INTERVAL_S = 2.0
# 默认值仍对应 Go2 仿真（test_monitor.py 会核对）；其他机型用 --profile 覆盖
MAP_FRAME, BASE_FRAME = 'map', 'base_footprint'


@dataclass
class MonitorState:
    """从巡检事件里累计出来的进度，跟着位姿一起打印。"""
    point: str | None = None
    index: int = 0
    total: int = 0
    succeeded: int = 0
    skipped: int = 0
    battery_percent: float | None = None
    status: str | None = None

    def update(self, record: dict) -> None:
        event = record.get('event')
        if event == 'run_started':
            # 同一个监控终端可能连续看两轮巡检：新一轮开始时清掉上一轮的进度
            self.point = None
            self.index = 0
            self.total = record.get('total') or 0
            self.succeeded = 0
            self.skipped = 0
            self.battery_percent = None
            self.status = None
        elif event == 'point_started':
            self.point = record.get('point')
            self.index = record.get('index') or 0
            self.total = record.get('total') or 0
        elif event == 'photo_saved':
            self.succeeded += 1
        elif event == 'point_skipped':
            self.skipped += 1
        elif event == 'battery_low':
            self.battery_percent = record.get('battery_percent')
        elif event in ('charging_started', 'charging_progress', 'charging_complete'):
            self.battery_percent = record.get('battery_percent')
        elif event == 'run_finished':
            self.status = record.get('status')

    def progress(self) -> str:
        parts = []
        if self.total:
            parts.append(f'进度 {self.index}/{self.total}' + (f'（{self.point}）' if self.point else ''))
        parts.append(f'成功 {self.succeeded}  跳过 {self.skipped}')
        if self.battery_percent is not None:
            parts.append(f'电量 {self.battery_percent:g}%（模拟）')
        if self.status:
            parts.append(f'状态 {self.status}')
        return '   '.join(parts)


def pose_line(x: float, y: float, yaw: float, state: MonitorState) -> str:
    return f'位姿 x={x:.2f} y={y:.2f} 朝向 {math.degrees(yaw):.1f}°   {state.progress()}'


def waiting_line(map_frame: str = MAP_FRAME, base_frame: str = BASE_FRAME) -> str:
    return (f'等待定位：还没有 {map_frame} → {base_frame} 的 TF'
            '（AMCL 没起来，或机器人/仿真没在跑）')


class PatrolMonitor(Node):
    def __init__(self, interval_s: float = DEFAULT_INTERVAL_S,
                 map_frame: str = MAP_FRAME, base_frame: str = BASE_FRAME) -> None:
        super().__init__('go2_patrol_monitor')
        self.map_frame, self.base_frame = map_frame, base_frame
        self.state = MonitorState()
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)  # noqa: F841 - 监听器必须留着
        self._waiting_reported = False
        self.create_subscription(String, EVENT_TOPIC, self._on_event, 10)
        self.create_timer(interval_s, self._print_pose)

    def _on_event(self, msg: String) -> None:
        try:
            record = json.loads(msg.data)
            line = format_event(record)
        except (json.JSONDecodeError, KeyError, TypeError, AttributeError) as exc:
            # 监控不能被一条坏事件带崩：记一条警告，继续等下一条
            self.get_logger().warning(f'巡检事件无法解析，已忽略：{type(exc).__name__}: {exc}')
            return
        self.state.update(record)
        print(line, flush=True)
        self._waiting_reported = False       # 巡检开始了，下次查不到位姿要再提示一次

    def _print_pose(self) -> None:
        """定时器回调（执行器线程）。"""
        try:
            transform = self._tf_buffer.lookup_transform(
                self.map_frame, self.base_frame, Time())
        except TransformException:
            if not self._waiting_reported:   # 只提示一次，不刷屏
                print(f'[{wall_clock()}] {waiting_line(self.map_frame, self.base_frame)}',
                      flush=True)
                self._waiting_reported = True
            return
        translation = transform.transform.translation
        orientation = transform.transform.rotation
        yaw = yaw_from_quaternion(orientation.x, orientation.y, orientation.z, orientation.w)
        print(f'[{wall_clock()}] '
              f'{pose_line(translation.x, translation.y, yaw, self.state)}', flush=True)


def parse_args(argv=None):
    """解析命令行参数。launch 启动节点时会在末尾追加 `--ros-args ...`，先把它摘掉。"""
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--interval', type=float, default=DEFAULT_INTERVAL_S,
                        help=f'隔多少秒打印一次位姿（默认 {DEFAULT_INTERVAL_S:g}）')
    parser.add_argument('--profile', default=None,
                        help='机器人配置 YAML 路径或名称（默认读环境变量 ROS2_DEMO_PROFILE）')
    if argv is None:
        argv = sys.argv[1:]
    args = parser.parse_args(rclpy.utilities.remove_ros_args(args=argv))
    if args.interval <= 0:
        parser.error('--interval 必须大于 0')
    return args


def main(argv=None) -> int:
    args = parse_args(argv)
    profile_ref = args.profile or os.environ.get('ROS2_DEMO_PROFILE')
    map_frame, base_frame = MAP_FRAME, BASE_FRAME
    if profile_ref:
        try:
            profile = resolve_robot_profile(profile_ref)
        except ProfileConfigError as exc:
            print(f'监控没有启动：{exc}', file=sys.stderr)
            return 1
        map_frame, base_frame = profile.frames.map, profile.frames.base
    # 不装 rclpy 的信号处理器：Ctrl-C 就是普通的 KeyboardInterrupt
    rclpy.init(args=None, signal_handler_options=SignalHandlerOptions.NO)
    node = PatrolMonitor(args.interval, map_frame, base_frame)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        print('\n监控已退出', flush=True)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
