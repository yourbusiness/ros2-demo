#!/usr/bin/env python3
"""动车前体检：把建图要用的数据源一次查完，逐项打印是否通过。

检查项（每项的通过条件都在 check_rules.py 里，阈值/话题/frame 来自机器人配置）：
  仿真时钟（仅 require_clock=true 的机型）、激光雷达、里程计、关节状态、
  TF（map → scan frame）、地图、SLAM 状态

mapping.launch.py 启动时会自动跑一遍，结果直接打印在启动终端里；
中途想再查一次（比如重开了 RViz、仿真卡过一下）可以手动跑：
  ros2 run ros2_demo_go2_mapping pre_drive_check            # 最多等 90 s
  ros2 run ros2_demo_go2_mapping pre_drive_check --timeout 30 --profile <机器人 yaml>

全部通过就立刻退出，不会等满超时。每 15 s 打印一行进度。

退出码：0 = 全部通过；1 = 超时仍有项没过，或者被 Ctrl-C 中断。
"""
import argparse
import os
import sys
import time
from collections import deque

import rclpy
from lifecycle_msgs.srv import GetState
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState, LaserScan
from tf2_ros import Buffer, TransformListener

from ros2_demo_go2_mapping import check_rules
from ros2_demo_robot_profile.robot_profile import (
    ProfileConfigError,
    resolve_robot_profile,
)

EXIT_OK = 0
EXIT_FAIL = 1
DEFAULT_TIMEOUT_S = 90.0
DEFAULT_PROFILE = 'go2_sim'
ARRIVAL_WINDOW = 20            # 每个话题保留最近多少个到达时刻，用来估频率
SPIN_TIMEOUT_S = 0.05
PROGRESS_INTERVAL_S = 15.0
SLAM_REQUERY_S = 1.0           # SLAM 还没 active 时，隔多久再问一次
SLAM_LIFECYCLE_ACTIVE = 3


def _load_profile(profile_ref=None):
    ref = profile_ref or os.environ.get('ROS2_DEMO_PROFILE') or DEFAULT_PROFILE
    if isinstance(ref, str):
        return resolve_robot_profile(ref)
    return ref


class PreDriveCheck(Node):
    """订阅建图要用的全部话题，把“收到了什么”记下来；判定不在这里做。"""

    def __init__(self, context, profile=None):
        super().__init__('pre_drive_check', context=context)
        self.profile = profile or _load_profile()
        keys = ('clock', 'scan', 'odom', 'joints')
        self.arrivals = {key: deque(maxlen=ARRIVAL_WINDOW) for key in keys}
        self.scan_msg = None
        self.odom_frames = None
        self.joint_count = None
        self.map_msg = None
        self.slam_state = None
        self.slam_query_pending = False
        self.next_slam_query = 0.0

        if self.profile.sensors.require_clock:
            self.create_subscription(
                Clock, self.profile.topics.clock, self._mark_arrival('clock'), 10)
        self.create_subscription(
            LaserScan, self.profile.topics.scan, self._on_scan, qos_profile_sensor_data)
        self.create_subscription(
            Odometry, self.profile.topics.odom, self._on_odom, 10)
        self.create_subscription(
            JointState, self.profile.topics.joints, self._on_joints, 10)
        # /map 是 latched（transient_local）：订阅得晚也能收到最后一帧
        latched = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, '/map', self._on_map, latched)

        self.tf_buffer = Buffer(node=self)
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.slam_client = self.create_client(GetState, '/slam_toolbox/get_state')

    # ---------- 收数据 ----------
    def _mark_arrival(self, key):
        def on_message(_msg):
            self.arrivals[key].append(time.monotonic())
        return on_message

    def _on_scan(self, msg):
        self.scan_msg = msg
        self._mark_arrival('scan')(msg)

    def _on_odom(self, msg):
        self.odom_frames = (msg.header.frame_id, msg.child_frame_id)
        self._mark_arrival('odom')(msg)

    def _on_joints(self, msg):
        self.joint_count = len(msg.name)
        self._mark_arrival('joints')(msg)

    def _on_map(self, msg):
        self.map_msg = msg

    # ---------- 查 SLAM 状态（不阻塞） ----------
    def poll_slam(self):
        if self.slam_state == SLAM_LIFECYCLE_ACTIVE or self.slam_query_pending:
            return
        now = time.monotonic()
        if now < self.next_slam_query or not self.slam_client.service_is_ready():
            return
        self.slam_query_pending = True
        self.slam_client.call_async(GetState.Request()).add_done_callback(self._on_slam_state)

    def _on_slam_state(self, future):
        self.slam_query_pending = False
        self.next_slam_query = time.monotonic() + SLAM_REQUERY_S
        try:
            self.slam_state = future.result().current_state.id
        except Exception as exc:  # noqa: BLE001 - 应答异常要记日志并重试，不能静默吞掉
            self.get_logger().warning(f'查询 /slam_toolbox/get_state 失败，稍后重试：{exc}')

    # ---------- 判定 ----------
    def evaluate(self):
        results = []
        if self.profile.sensors.require_clock:
            results.append(check_rules.clock_result(list(self.arrivals['clock'])))
        results.extend([
            check_rules.scan_result(
                self.scan_msg, list(self.arrivals['scan']), self.profile),
            check_rules.odom_result(
                *(self.odom_frames or (None, None)), list(self.arrivals['odom']),
                self.profile),
            check_rules.joints_result(
                self.joint_count, list(self.arrivals['joints']), self.profile),
            check_rules.tf_result(self.tf_buffer.can_transform(
                self.profile.frames.scan, self.profile.frames.map, Time()), self.profile),
            check_rules.map_result(self.map_msg, self.profile),
            check_rules.slam_result(self.slam_state),
        ])
        return results


def _print(lines):
    print('\n'.join(lines), flush=True)


def run_check(timeout, profile_ref=None):
    """跑一次体检，返回退出码。"""
    try:
        profile = _load_profile(profile_ref)
    except ProfileConfigError as exc:
        print(f'读取机器人配置失败：{exc}', file=sys.stderr)
        return EXIT_FAIL
    context = rclpy.Context()
    # 不装 rclpy 的信号处理器：Ctrl-C 走正常的 KeyboardInterrupt，由下面统一处理
    rclpy.init(context=context, signal_handler_options=SignalHandlerOptions.NO)
    node = PreDriveCheck(context, profile)
    # 执行器必须绑定到上面这个上下文：不带参数的 spin_once 会去用“默认上下文”的全局执行器，
    # 而独立进程里默认上下文没有初始化，会直接崩溃
    executor = rclpy.executors.SingleThreadedExecutor(context=context)
    executor.add_node(node)
    try:
        started = time.monotonic()
        deadline = started + timeout
        next_progress = started + PROGRESS_INTERVAL_S
        while context.ok():
            executor.spin_once(timeout_sec=SPIN_TIMEOUT_S)
            node.poll_slam()
            results = node.evaluate()
            elapsed = time.monotonic() - started
            _, lines = check_rules.report(results, elapsed, timeout)
            if all(result.ok for result in results):
                _print(lines)
                return EXIT_OK
            if time.monotonic() >= deadline:
                _print(lines)
                return EXIT_FAIL
            if time.monotonic() >= next_progress:
                passed = sum(result.ok for result in results)
                print(f'体检等待中：已等 {elapsed:.0f} s，{passed}/{len(results)} 项通过',
                      flush=True)
                next_progress = time.monotonic() + PROGRESS_INTERVAL_S
        print('体检中断：ROS 上下文已被关闭', file=sys.stderr)
        return EXIT_FAIL
    except KeyboardInterrupt:
        print('体检被 Ctrl-C 中断，没有下结论', file=sys.stderr)
        return EXIT_FAIL
    finally:
        executor.remove_node(node)
        executor.shutdown()
        node.destroy_node()
        context.try_shutdown()


def parse_args(argv=None):
    """解析命令行参数。launch 启动节点时会在末尾追加 `--ros-args ...`，先把它摘掉，否则会被当成未知参数。"""
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--timeout', type=float, default=DEFAULT_TIMEOUT_S,
                        help=f'最多等多少秒（默认 {DEFAULT_TIMEOUT_S:g}）')
    parser.add_argument('--profile', default=None,
                        help='机器人配置 YAML 路径或名称（默认读环境变量 ROS2_DEMO_PROFILE，其次 go2_sim）')
    if argv is None:
        argv = sys.argv[1:]
    return parser.parse_args(rclpy.utilities.remove_ros_args(args=argv))


def main(argv=None) -> int:
    args = parse_args(argv)
    if args.timeout <= 0:
        print('--timeout 必须大于 0', file=sys.stderr)
        return EXIT_FAIL
    return run_check(args.timeout, args.profile)


if __name__ == '__main__':
    sys.exit(main())
