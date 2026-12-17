#!/usr/bin/env python3
"""巡检前体检：把巡检要用的数据源和 Nav2 一次查完，逐项打印是否通过。

检查项（话题、frame、阈值、生命周期节点来自机器人配置）：
  仿真时钟（仅 require_clock=true 的机型）、激光雷达、里程计、关节状态（规则复用建图包 check_rules）
  TF（map → scan frame）、地图、相机、定位（AMCL）、Nav2 生命周期、Nav2 动作服务器

01_start_sim.sh 启动时自动跑一遍（最多等 90 秒）；02_run_patrol.sh 开始巡检前再跑一遍（最多等 30 秒）。
全部通过就立刻退出（退出码 0）；超过 --timeout 秒还没齐就列出哪几项没过和原因（退出码 1）。
每 15 秒打一行进度。

用法：
  ros2 run ros2_demo_go2_patrol go2_patrol_preflight              # 最多等 90 s
  ros2 run ros2_demo_go2_patrol go2_patrol_preflight --timeout 30
  ros2 run ros2_demo_go2_patrol go2_patrol_preflight --profile <机器人 yaml>
"""
import argparse
from collections import deque
from functools import partial
import math
import os
import sys
import time

import rclpy
import rclpy.utilities
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.action import ActionClient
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
from sensor_msgs.msg import Image, JointState, LaserScan
from tf2_ros import Buffer, TransformException, TransformListener

from ros2_demo_go2_mapping import check_rules
from ros2_demo_go2_patrol.reporting import yaw_from_quaternion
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
LIFECYCLE_REQUERY_S = 1.0     # 还没 active 的生命周期节点隔多久重查一次（启动时状态会从 inactive 变成 active）
MIN_CAMERA_RATE_HZ = 1.0
MAP_FRAME = 'map'
SCAN_FRAME = 'base_scan'
# 和巡检配置里的 robot.base_frame 一致（test_monitor.py 会核对）
BASE_FRAME = 'base_footprint'
# 和巡检配置里的 robot.camera_topic 一致（test_package_contract.py 会核对）
CAMERA_TOPIC = '/front_camera/image_raw'
LIFECYCLE_ACTIVE = 3
# nav2_bringup 的两个生命周期管理器（localization、navigation）一共管理这 12 个节点（Jazzy）
NAV2_LIFECYCLE_NODES = (
    'map_server', 'amcl', 'controller_server', 'smoother_server', 'planner_server',
    'route_server', 'behavior_server', 'velocity_smoother', 'collision_monitor',
    'bt_navigator', 'waypoint_follower', 'docking_server',
)


def _load_profile(profile_ref=None):
    ref = profile_ref or os.environ.get('ROS2_DEMO_PROFILE') or DEFAULT_PROFILE
    if isinstance(ref, str):
        return resolve_robot_profile(ref)
    return ref


class PatrolPreflight(Node):
    """订阅巡检要用的全部话题、查 Nav2 的状态，把“收到了什么”记下来；判定不在这里做。"""

    def __init__(self, context, profile=None):
        super().__init__('go2_patrol_preflight', context=context)
        self.profile = profile or _load_profile()
        keys = ('clock', 'scan', 'odom', 'joints', 'image')
        self.arrivals = {key: deque(maxlen=ARRIVAL_WINDOW) for key in keys}
        self.scan_msg = None
        self.odom_frames = None
        self.joint_count = None
        self.map_msg = None
        self.image_msg = None
        self.lifecycle_states = {}
        self.lifecycle_pending = set()
        self._lifecycle_queried_at = {}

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
        self.create_subscription(
            Image, self.profile.topics.camera, self._on_image, qos_profile_sensor_data)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.lifecycle_clients = {
            name: self.create_client(GetState, f'/{name}/get_state')
            for name in self.profile.nav2.lifecycle_nodes}
        self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')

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

    def _on_image(self, msg):
        self.image_msg = msg
        self._mark_arrival('image')(msg)

    # ---------- 查 Nav2 生命周期（不阻塞） ----------
    def poll_lifecycle(self):
        now = time.monotonic()
        for name, client in self.lifecycle_clients.items():
            if name in self.lifecycle_pending or not client.service_is_ready():
                continue
            if self.lifecycle_states.get(name) == LIFECYCLE_ACTIVE:
                continue
            # Nav2 启动过程中状态会从 unconfigured/inactive 变成 active，第一次查到的状态可能还不是最终状态
            last = self._lifecycle_queried_at.get(name)
            if last is not None and now - last < LIFECYCLE_REQUERY_S:
                continue
            self.lifecycle_pending.add(name)
            self._lifecycle_queried_at[name] = now
            client.call_async(GetState.Request()).add_done_callback(
                partial(self._on_lifecycle_state, name))

    def _on_lifecycle_state(self, name, future):
        self.lifecycle_pending.discard(name)
        try:
            self.lifecycle_states[name] = future.result().current_state.id
        except Exception as exc:  # noqa: BLE001 - 应答异常要记日志并重试，不能静默吞掉
            self.get_logger().warning(f'查询 /{name}/get_state 失败，稍后重试：{exc}')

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
            self._tf_result(),
            self._map_result(),
            self._camera_result(),
            self._amcl_result(),
            self._lifecycle_result(),
            self._nav_result(),
        ])
        return results

    def _tf_result(self):
        name = 'TF'
        map_frame, scan_frame = self.profile.frames.map, self.profile.frames.scan
        if self.tf_buffer.can_transform(scan_frame, map_frame, Time()):
            return check_rules.CheckResult(
                name, True,
                f'{map_frame} → {scan_frame} 可以变换（AMCL、里程计、机器人模型三段 TF 都通）')
        return check_rules.CheckResult(
            name, False,
            f'{map_frame} → {scan_frame} 变换不了：可能是 AMCL 还没发 map→odom（等 Nav2 激活）、'
            '里程计 TF 没桥接，或 robot_state_publisher 没收到关节状态')

    def _map_result(self):
        name = '地图'
        if self.map_msg is None:
            return check_rules.CheckResult(
                name, False, '没收到 /map：map_server 没加载地图，看 T1 日志里 map_server 的报错')
        info = self.map_msg.info
        detail = (f'{info.width} × {info.height} 格，{info.resolution:g} m/格，'
                  f'{info.width * info.resolution:.1f} × {info.height * info.resolution:.1f} m')
        resolution = self.profile.sensors.map_resolution
        ok = (info.width >= check_rules.MAP_MIN_CELLS
              and info.height >= check_rules.MAP_MIN_CELLS
              and abs(info.resolution - resolution) < 1e-9)
        if not ok:
            detail += (f'；要求大于 1×1、{resolution:g} m/格'
                       '（地图和建图时的分辨率不一致）')
        return check_rules.CheckResult(name, ok, detail)

    def _camera_result(self):
        name = '相机'
        topic = self.profile.topics.camera
        if self.image_msg is None:
            return check_rules.CheckResult(
                name, False, f'没收到 {topic}：相机或驱动/桥接没通')
        rate = check_rules.rate_hz(list(self.arrivals['image']))
        detail = (f'{self.image_msg.width} × {self.image_msg.height}，'
                  f'{self.image_msg.encoding}，{rate:.1f} Hz')
        min_rate = max(MIN_CAMERA_RATE_HZ, self.profile.sensors.camera_min_rate_hz)
        expected_encoding = self.profile.sensors.camera_encoding
        encoding_ok = not expected_encoding or self.image_msg.encoding == expected_encoding
        ok = rate >= min_rate and encoding_ok
        if not ok:
            detail += f'；要求 ≥ {min_rate:g} Hz'
            if expected_encoding and not encoding_ok:
                detail += f'、编码 {expected_encoding}'
        return check_rules.CheckResult(name, ok, detail)

    def _amcl_result(self):
        name = '定位（AMCL）'
        map_frame, base_frame = self.profile.frames.map, self.profile.frames.base
        # 用 TF 而不是 /amcl_pose：AMCL 只在重定位或机器人移动后发 /amcl_pose，静止时收不到；
        # map→odom 的 TF 则由 AMCL 持续发布（巡检前体检在机器人静止时也要能通过）
        try:
            transform = self.tf_buffer.lookup_transform(map_frame, base_frame, Time())
        except TransformException as exc:
            return check_rules.CheckResult(
                name, False,
                f'没拿到 {map_frame} → {base_frame} 的位姿：AMCL 没激活或还没发 map→odom，'
                f'或者里程计 TF 没桥接（{type(exc).__name__}）')
        translation = transform.transform.translation
        rotation = transform.transform.rotation
        yaw = math.degrees(yaw_from_quaternion(
            rotation.x, rotation.y, rotation.z, rotation.w))
        return check_rules.CheckResult(
            name, True, f'x={translation.x:.2f}  y={translation.y:.2f}  朝向 {yaw:.1f}°')

    def _lifecycle_result(self):
        name = 'Nav2 生命周期'
        expected_nodes = self.profile.nav2.lifecycle_nodes
        missing = [node for node in expected_nodes if node not in self.lifecycle_states]
        if missing:
            return check_rules.CheckResult(
                name, False,
                f'还没等到 {len(missing)} 个节点的应答：{", ".join(missing)}'
                '（节点没起来，或者名字不对）')
        not_active = [f'{node}（{check_rules.LIFECYCLE_LABELS.get(state, state)}）'
                      for node, state in self.lifecycle_states.items()
                      if state != LIFECYCLE_ACTIVE]
        if not_active:
            return check_rules.CheckResult(
                name, False, f'{len(not_active)} 个节点还不是 active：{", ".join(not_active)}'
                '（看 T1 日志里 lifecycle_manager 的报错）')
        return check_rules.CheckResult(
            name, True, f'{len(self.lifecycle_states)} 个节点都是 active')

    def _nav_result(self):
        name = 'Nav2 动作服务器'
        if self.nav_client.server_is_ready():
            return check_rules.CheckResult(name, True, '/navigate_to_pose 可用')
        return check_rules.CheckResult(
            name, False, '等待 /navigate_to_pose 动作服务器（bt_navigator 激活后才会出现）')


def report(results, elapsed, timeout):
    """把各项结果排成一张表。返回 (是否全部通过, 要打印的行)。"""
    lines = ['---------------- 巡检前体检 ----------------']
    lines.extend(
        f'[{"PASS" if result.ok else "FAIL"}] {result.name}：{result.detail}'
        for result in results)
    failed = [result for result in results if not result.ok]
    if failed:
        lines.append(
            f'巡检体检未通过（等了 {timeout:g} s）：{len(failed)} 项没过，先不要开始巡检。'
            '按上面 [FAIL] 行里的提示排查，排障表见 docs/patrol/patrol.md')
    else:
        lines.append(f'巡检体检通过（用时 {elapsed:.1f} s）：{len(results)} 项全部正常，可以开始巡检了')
    return not failed, lines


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
    node = PatrolPreflight(context, profile)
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
            node.poll_lifecycle()
            results = node.evaluate()
            elapsed = time.monotonic() - started
            _, lines = report(results, elapsed, timeout)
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


def _print(lines):
    print('\n'.join(lines), flush=True)


def parse_args(argv=None):
    """解析命令行参数。launch 启动节点时会在末尾追加 `--ros-args ...`，先把它摘掉。"""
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
