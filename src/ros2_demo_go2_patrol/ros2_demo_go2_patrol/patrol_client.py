"""Go2 厂房巡检客户端：一条巡检任务从头跑到尾。

流程：逐个巡检点 → 到点后检查巡检条件（停稳、相机出图、模拟光照合适；不合适就调整曝光重试一次）
→ 拍照存成 PNG，记下机器人实际位姿和模拟读数 → 所有点位结束后返回充电点，模拟充电。
任何一步出问题都先重试一次，还不行就记录下来、跳过，继续下一个点。

线程分工：巡检流程在后台线程里顺序执行（run_mission）；ROS 回调（导航结果、相机、里程计、TF）
由主线程的执行器处理。tf2 的缓冲区读写不加锁，所以查位姿放在执行器线程的定时器里做，
后台线程只取结果。

用法：
  ros2 run ros2_demo_go2_patrol go2_patrol_client
  ros2 run ros2_demo_go2_patrol go2_patrol_client --ros-args -p waypoints_file:=<yaml> -p output_dir:=<目录>

退出码：0 = 跑完了（succeeded 或 completed_with_skips）；130 = 被 Ctrl-C 中断；1 = 其它失败。
"""
import json
import os
import signal
import sys
import threading
import time
import traceback

from ament_index_python.packages import get_package_share_directory
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from sensor_msgs.msg import Image
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

from ros2_demo_go2_patrol.conditions import ConditionSample, evaluate_conditions
from ros2_demo_go2_patrol.image_io import save_image_png
from ros2_demo_go2_patrol.navigation import NavigateToPoseDriver, wait_until
from ros2_demo_go2_patrol.reporting import (
    EVENT_TOPIC,
    RunReporter,
    format_charging_line,
    format_event,
    format_point_line,
    format_recharge_line,
    new_run_id,
    simulated_measurements,
    wall_time,
)
from ros2_demo_go2_patrol.patrol_config import (
    PatrolConfig,
    WaypointConfigError,
    load_patrol_config,
)

POSE_POLL_S = 0.1           # 执行器线程查位姿的间隔
POSE_TIMEOUT_S = 3.0        # 后台线程最多等多久
CHARGING_STEPS = 5          # 模拟充电分几步走到 100%
SHUTDOWN_TIMEOUT_S = 30.0   # 最多等后台线程多久
COMPLETED_STATUSES = ('succeeded', 'completed_with_skips')
EXIT_OK, EXIT_ERROR, EXIT_INTERRUPTED = 0, 1, 130


class CaptureError(Exception):
    """拍照存档过程中的失败（位姿读不到、没有图像）。"""


class PatrolClient(Node):
    def __init__(self, config: PatrolConfig, output_dir: str,
                 action_name: str = 'navigate_to_pose') -> None:
        super().__init__('go2_patrol_client')
        self.config = config
        self.reporter = RunReporter(output_dir, new_run_id())
        self.nav = NavigateToPoseDriver(self, action_name)

        self._event_pub = self.create_publisher(String, EVENT_TOPIC, 10)
        self.create_subscription(
            Image, config.robot.camera_topic, self._on_image, qos_profile_sensor_data)
        self.create_subscription(Odometry, config.robot.odom_topic, self._on_odom, 10)
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)  # noqa: F841 - 监听器必须留着
        # 后台线程和执行器线程共用的状态，一律先拿 self._lock
        self._lock = threading.Lock()
        self._image = None
        self._image_received_at = 0.0
        self._speeds = None            # (线速度 m/s, 角速度 rad/s)
        self._pose_request = False
        self._pose_result = None
        self._stop_requested = False
        self._charging = {'status': 'not_started', 'battery_percent': None}
        self._recharge = None          # 中途电量不足返航充电的结果；没触发就是 None
        self._finished = False
        self.create_timer(POSE_POLL_S, self._capture_pose_if_requested)

    # ---------- 执行器线程里的回调 ----------
    def _on_image(self, msg: Image) -> None:
        with self._lock:
            self._image = msg
            self._image_received_at = time.monotonic()

    def _on_odom(self, msg: Odometry) -> None:
        twist = msg.twist.twist
        with self._lock:
            self._speeds = (twist.linear.x, twist.angular.z)

    def _capture_pose_if_requested(self) -> None:
        """在执行器线程里查 TF（tf2 缓冲不加锁，不能和监听回调并发），结果留给后台线程取。"""
        with self._lock:
            if not self._pose_request:
                return
        try:
            transform = self._tf_buffer.lookup_transform(
                self.config.frame_id, self.config.robot.base_frame, Time())
            translation = transform.transform.translation
            rotation = transform.transform.rotation
            result = {'frame_id': self.config.frame_id, 'x': translation.x, 'y': translation.y,
                      'orientation': {'x': rotation.x, 'y': rotation.y,
                                      'z': rotation.z, 'w': rotation.w}}
        except Exception as exc:  # noqa: BLE001 - 查不到就把原因交给后台线程
            result = f'{type(exc).__name__}: {exc}'
        with self._lock:
            self._pose_result = result
            self._pose_request = False

    # ---------- 后台线程 ----------
    def request_stop(self) -> None:
        """要求尽快停下：取消当前导航目标。Ctrl-C 和收尾时调用，可以重复调用。"""
        self._stop_requested = True
        self.nav.cancel_active_goal()

    def _interrupted(self) -> bool:
        return self._stop_requested or not self.context.ok()

    def _emit(self, event: str, point=None, attempt: int = 0, **fields) -> dict:
        record = self.reporter.emit(event, point, attempt, **fields)
        log = self.get_logger()
        if event.endswith(('_failed', '_skipped')):
            log.warning(format_event(record))
        else:
            log.info(format_event(record))
        try:
            self._event_pub.publish(String(data=json.dumps(record, ensure_ascii=False)))
        except Exception as exc:  # noqa: BLE001 - 话题发布失败不影响已经落盘的记录
            log.warning(f'发布巡检事件失败：{type(exc).__name__}: {exc}')
        return record

    def _pose_ready(self) -> bool:
        with self._lock:
            return self._pose_result is not None

    def _latest_pose(self) -> dict:
        with self._lock:
            self._pose_result = None
            self._pose_request = True
        wait_until(self._pose_ready, POSE_TIMEOUT_S, self._interrupted)
        with self._lock:
            result = self._pose_result
            self._pose_request = False
        if not isinstance(result, dict):
            raise CaptureError(f'读取机器人位姿失败：{result if result is not None else "超时"}')
        return result

    def _speeds_stable(self) -> bool:
        with self._lock:
            speeds = self._speeds
        if speeds is None:
            return False
        capture = self.config.capture
        return (abs(speeds[0]) <= capture.stable_linear_speed_mps
                and abs(speeds[1]) <= capture.stable_angular_speed_rps)

    def _image_fresh(self) -> bool:
        with self._lock:
            image, received_at = self._image, self._image_received_at
        return (image is not None
                and time.monotonic() - received_at <= self.config.capture.image_timeout_s)

    def _condition_sample(self, waypoint, gain: float) -> ConditionSample:
        with self._lock:
            speeds = self._speeds
        linear, angular = speeds if speeds is not None else (None, None)
        return ConditionSample(linear, angular, self._image_fresh(),
                               waypoint.simulated_light_lux, gain)

    def _capture(self, waypoint, gain: float) -> dict:
        pose = self._latest_pose()
        with self._lock:
            image = self._image
        if image is None:
            raise CaptureError('拍照时没有相机图像')
        relative = f'images/{waypoint.name}.png'
        save_image_png(image, os.path.join(self.reporter.run_dir, relative), gain)
        return {
            'name': waypoint.name, 'device': waypoint.device, 'status': 'succeeded',
            'target_pose': {'x': waypoint.x, 'y': waypoint.y, 'yaw': waypoint.yaw},
            'actual_pose': pose, 'timestamp': wall_time(), 'photo': relative,
            'exposure_gain': gain,
            'measurements': simulated_measurements(self.reporter.run_id, waypoint.name),
        }

    def _skip(self, waypoint, reason: str) -> None:
        self.reporter.add_point_result({
            'name': waypoint.name, 'device': waypoint.device, 'status': 'skipped',
            'target_pose': {'x': waypoint.x, 'y': waypoint.y, 'yaw': waypoint.yaw},
            'reason': reason, 'photo': None, 'measurements': None,
        })
        self._emit('point_skipped', waypoint.name, reason=reason)

    def _inspect(self, waypoint) -> None:
        """到点后的巡检：等停稳、等相机出图 → 查条件（不满足就调曝光重试）→ 拍照存档。失败到底就记录并跳过。"""
        capture, retry = self.config.capture, self.config.retry
        gain, adjustments = 1.0, []
        reason = '未知错误'
        for attempt in range(1, retry.max_retries + 2):
            if self._interrupted():
                return
            wait_until(self._speeds_stable, capture.settle_timeout_s, self._interrupted)
            if self._interrupted():
                return
            # 相机可能刚开始出图：先等一帧新的，不占重试次数
            wait_until(self._image_fresh, capture.image_timeout_s, self._interrupted)
            if self._interrupted():
                return
            result = evaluate_conditions(self._condition_sample(waypoint, gain), capture)
            if not result.ok:
                reason = result.reason
                self._emit('condition_failed', waypoint.name, attempt, reason=reason,
                           effective_lux=round(result.effective_lux, 1), exposure_gain=gain)
                if attempt > retry.max_retries:
                    break
                if result.next_gain is not None:
                    previous, gain = gain, result.next_gain
                    adjustments.append(result.reason)
                    self._emit('condition_adjusted', waypoint.name, attempt,
                               previous_gain=previous, exposure_gain=gain)
                # 没停稳、没有图像：重试时再等一轮
                continue
            if self._interrupted():
                return
            try:
                point = self._capture(waypoint, gain)
            except Exception as exc:  # noqa: BLE001 - 拍照失败带着原因走重试 / 跳过流程
                reason = f'{type(exc).__name__}: {exc}'
                self._emit('capture_failed', waypoint.name, attempt, reason=reason)
                if attempt <= retry.max_retries:
                    continue
                break
            point['effective_lux'] = round(result.effective_lux, 1)
            point['condition_adjustments'] = adjustments
            self.reporter.add_point_result(point)
            self._emit('photo_saved', waypoint.name, attempt, photo=point['photo'],
                       exposure_gain=gain, effective_lux=point['effective_lux'],
                       pose=point['actual_pose'], measurements=point['measurements'])
            return
        if self._interrupted():
            return
        self._skip(waypoint, reason)

    def _points_status(self) -> str:
        return ('completed_with_skips' if self.reporter.counts()['skipped'] else 'succeeded')

    def _mark_interrupted(self) -> str:
        self._emit('run_interrupted',
                   reason='收到停止请求' if self._stop_requested else 'ROS 上下文已关闭')
        if self._charging['status'] == 'charging':
            self._charging['status'] = 'interrupted'
        if self._recharge is not None and self._recharge.get('status') in ('returning', 'charging'):
            self._recharge['status'] = 'interrupted'
        return 'interrupted'

    def _run_simulated_charge(self, charger, target: dict, initial_percent: float,
                              reason: str = '') -> str:
        """模拟充电并把结果写进 target；返回 charged 或 interrupted。reason 会带进充电事件。"""
        extra = {'reason': reason} if reason else {}
        target.clear()
        target.update({'status': 'charging', 'battery_percent': initial_percent,
                       'initial_percent': initial_percent, 'simulated': True})
        self._emit('charging_started', charger.name, battery_percent=initial_percent,
                   simulated=True, **extra)
        duration = self.config.charging.duration_s
        for step in range(1, CHARGING_STEPS + 1):
            if wait_until(self._interrupted, duration / CHARGING_STEPS):
                target['status'] = 'interrupted'
                return 'interrupted'
            target['battery_percent'] = round(
                initial_percent + (100.0 - initial_percent) * step / CHARGING_STEPS, 1)
            self._emit('charging_progress', charger.name,
                       battery_percent=target['battery_percent'], simulated=True, **extra)
        target.update(status='charged', battery_percent=100.0, finished_at=wall_time())
        self._emit('charging_complete', charger.name, battery_percent=100.0,
                   simulated=True, **extra)
        return 'charged'

    def _return_and_charge(self) -> str:
        if self._interrupted():
            return self._mark_interrupted()
        retry, charging = self.config.retry, self.config.charging
        charger = self.config.charging_point
        if charger is None:
            self._charging = {'status': 'skipped', 'battery_percent': None}
            return self._points_status()
        self._emit('return_started', charger.name)
        arrived, reason = self.nav.go_to(charger, self.config.frame_id, retry.max_retries,
                                         retry.navigation_timeout_s, retry.server_wait_timeout_s,
                                         self._emit, self._interrupted)
        if self._interrupted():
            return self._mark_interrupted()
        if not arrived:
            self._charging = {'status': 'not_reached', 'battery_percent': None, 'reason': reason}
            self._emit('return_failed', charger.name, reason=reason)
            return 'charge_failed'
        self._emit('return_succeeded', charger.name)

        if charging.mode == 'manual':
            self._charging = {'status': 'manual', 'battery_percent': None,
                              'simulated': False}
            self._emit('charging_manual_required', charger.name,
                       battery_percent=None, simulated=False)
            return self._points_status()

        if self._run_simulated_charge(charger, self._charging,
                                      charging.initial_percent) == 'interrupted':
            return self._mark_interrupted()
        return self._points_status()

    def _handle_low_battery(self, index: int, total: int) -> str | None:
        """触发点处理完后：记录进度 → 返回充电点模拟充电 → 从下一个未完成点继续。

        正常返回 None；需要中止整轮巡检时返回 interrupted 或 recharge_failed。
        """
        low, charger, retry = self.config.low_battery, self.config.charging_point, self.config.retry
        if self._interrupted():
            return self._mark_interrupted()
        remaining = [waypoint.name for waypoint in self.config.waypoints[index:]]
        next_waypoint = remaining[0] if remaining else None
        completed = [{'name': result['name'], 'status': result['status'],
                      'photo': result.get('photo')}
                     for result in self.reporter.point_results]
        progress = {
            'run_id': self.reporter.run_id,
            'reason': 'low_battery',
            'phase': 'recharging',
            'updated_at': wall_time(),
            'triggered_after': low.after_waypoint,
            'battery_percent': low.battery_percent,
            'threshold_percent': low.threshold_percent,
            'total': total,
            'completed': completed,
            'remaining': remaining,
            'next_waypoint': next_waypoint,
            'charging_point': charger.name,
        }
        self._emit('battery_low', low.after_waypoint,
                   battery_percent=low.battery_percent,
                   threshold_percent=low.threshold_percent, simulated=True)
        self.reporter.write_progress(progress)
        self._emit('progress_saved', low.after_waypoint, file='progress.json',
                   completed=len(completed), total=total,
                   remaining=len(remaining), next_waypoint=next_waypoint)
        recharge = {
            'reason': 'low_battery',
            'triggered_after': low.after_waypoint,
            'triggered_at': wall_time(),
            'battery_percent': low.battery_percent,
            'threshold_percent': low.threshold_percent,
            'status': 'returning',
            'charging': None,
            'next_waypoint': next_waypoint,
            'remaining': remaining,
            'progress_file': 'progress.json',
        }
        self._recharge = recharge
        self._emit('recharge_started', charger.name, reason='low_battery')
        arrived, reason = self.nav.go_to(charger, self.config.frame_id, retry.max_retries,
                                         retry.navigation_timeout_s, retry.server_wait_timeout_s,
                                         self._emit, self._interrupted)
        if self._interrupted():
            return self._mark_interrupted()
        if not arrived:
            recharge.update(status='not_reached', reason=reason)
            self._emit('recharge_failed', charger.name, reason=reason)
            return 'recharge_failed'
        self._emit('recharge_succeeded', charger.name)
        recharge['status'] = 'charging'
        recharge_charging = {}
        recharge['charging'] = recharge_charging
        if self._run_simulated_charge(charger, recharge_charging, low.battery_percent,
                                      reason='low_battery') == 'interrupted':
            recharge['status'] = 'interrupted'
            return self._mark_interrupted()
        recharge['status'] = 'charged'
        resumed_at = wall_time()
        progress.update(phase='resumed', updated_at=resumed_at,
                        battery_percent=100.0, resumed_at=resumed_at)
        self.reporter.write_progress(progress)
        self._emit('resume_started', next_waypoint, index=index + 1, total=total,
                   remaining=len(remaining), battery_percent=100.0)
        return None

    def _execute(self) -> str:
        retry = self.config.retry
        if not wait_until(self.nav.server_is_ready, retry.server_wait_timeout_s, self._interrupted):
            if self._interrupted():
                return self._mark_interrupted()
            reason = f'等待 /navigate_to_pose 超时（{retry.server_wait_timeout_s:g} s）：Nav2 没有起来'
            self._emit('run_failed', reason=reason)
            return 'failed'
        total = len(self.config.waypoints)
        low_battery = self.config.low_battery
        for index, waypoint in enumerate(self.config.waypoints, start=1):
            if self._interrupted():
                return self._mark_interrupted()
            self._emit('point_started', waypoint.name, index=index, total=total,
                       device=waypoint.device)
            arrived, reason = self.nav.go_to(waypoint, self.config.frame_id, retry.max_retries,
                                             retry.navigation_timeout_s, retry.server_wait_timeout_s,
                                             self._emit, self._interrupted)
            if self._interrupted():
                return self._mark_interrupted()
            if arrived:
                self._inspect(waypoint)
                if self._interrupted():
                    return self._mark_interrupted()
            else:
                self._skip(waypoint, reason)
            if low_battery is not None and waypoint.name == low_battery.after_waypoint:
                status = self._handle_low_battery(index, total)
                if status is not None:
                    return status
        return self._return_and_charge()

    def _print_summary(self, summary: dict) -> None:
        counts = summary['counts']
        lines = ['---------------- 巡检结果 ----------------',
                 f"点位：{counts['total']} 个，成功 {counts['succeeded']} 个，"
                 f"跳过 {counts['skipped']} 个"]
        lines += [format_point_line(point) for point in summary['points']]
        recharge_line = format_recharge_line(summary.get('recharge'))
        if recharge_line:
            lines.append(recharge_line)
        lines.append(format_charging_line(summary['charging']))
        lines.append(f'结果目录：{self.reporter.run_dir}')
        lines.append('  照片在 images/，逐条事件在 records.jsonl，总结在 summary.json')
        lines.append(f"巡检结束：{summary['status']}")
        print('\n'.join(lines), flush=True)

    def run_mission(self) -> str:
        """跑完整条巡检，返回最终状态：succeeded / completed_with_skips / charge_failed /
        recharge_failed / failed / interrupted。"""
        if self._finished:
            raise RuntimeError('run_mission() 只能执行一次')
        self._finished = True
        self._emit('run_started', total=len(self.config.waypoints),
                   charging_point=(self.config.charging_point.name
                                   if self.config.charging_point else None),
                   output_dir=str(self.reporter.run_dir))
        try:
            status = self._execute()
        except Exception as exc:  # noqa: BLE001 - 没预料到的异常也要落盘，不能只留一段 traceback
            self.get_logger().error(f'巡检因未预料的异常中止：{type(exc).__name__}: {exc}')
            self.get_logger().error(traceback.format_exc())
            self._emit('run_failed', reason=f'{type(exc).__name__}: {exc}')
            status = 'failed'
        self._emit('run_finished', status=status, counts=self.reporter.counts(),
                   charging=self._charging['status'])
        summary = self.reporter.finish(status, self._charging, self._recharge)
        self._print_summary(summary)
        return status


def read_launch_parameters(default_file: str) -> tuple[str, str]:
    """读取命令行 / launch 给的启动参数（临时节点，读完即销毁）。"""
    loader = rclpy.create_node('go2_patrol_client_params')
    try:
        return (loader.declare_parameter('waypoints_file', default_file).value,
                loader.declare_parameter('output_dir', '').value)
    finally:
        loader.destroy_node()


def resolve_output_dir(output_dir: str) -> str:
    """相对路径以仓库根目录为基准（脚本通过 GO2_PATROL_WS_ROOT 传入）；没有这个变量时按当前目录。"""
    if os.path.isabs(output_dir):
        return output_dir
    return os.path.abspath(os.path.join(os.environ.get('GO2_PATROL_WS_ROOT', '.'), output_dir))


def build_patrol_client(waypoints_file: str, output_override: str = '') -> PatrolClient:
    """读航点配置并建巡检节点。配置有问题时抛 WaypointConfigError，这时还没有建任何目录。

    output_override 是命令行 / launch 传来的输出目录；为空就用配置文件里的 output_dir。
    """
    config = load_patrol_config(waypoints_file)
    return PatrolClient(config, resolve_output_dir(output_override or config.output_dir))


class StopFlag:
    """自己的 SIGINT 处理器：第一次 Ctrl-C 只记一个标记，由主循环发现后收尾；第二次恢复默认行为，强制退出。

    不用默认的 KeyboardInterrupt：它可能在底层 C++ 调用（例如 DDS 收消息）中间抛出，
    偶尔会被转换成 RuntimeError，打断“取消导航目标、保存已有记录”的收尾。
    """

    def __init__(self) -> None:
        self.set = False

    def handle(self, signum, frame) -> None:
        if self.set:
            signal.signal(signal.SIGINT, signal.SIG_DFL)
            os.kill(os.getpid(), signal.SIGINT)
        self.set = True


def _spin_until(executor, done, stop: StopFlag) -> None:
    """反复转执行器直到 done() 为真。收到 Ctrl-C 之后执行器抛出的异常不再往上抛。"""
    while not done():
        try:
            executor.spin_once(timeout_sec=0.1)
        except Exception:  # noqa: BLE001 - 只有在已经要求停止时才吞掉，否则原样抛出
            if not stop.set:
                raise
            return


def run() -> str:
    default_file = os.path.join(get_package_share_directory('ros2_demo_go2_patrol'),
                                'config', 'go2_factory_20x15.yaml')
    waypoints_file, output_override = read_launch_parameters(default_file)
    try:
        node = build_patrol_client(waypoints_file, output_override)
    except (WaypointConfigError, OSError) as exc:
        print(f'巡检没有启动：{exc}', file=sys.stderr)
        return 'failed'

    stop = StopFlag()
    signal.signal(signal.SIGINT, stop.handle)   # 只能在主线程里装
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    outcome = []
    worker = threading.Thread(target=lambda: outcome.append(node.run_mission()), daemon=True)
    worker.start()
    try:
        _spin_until(executor, lambda: stop.set or not worker.is_alive(), stop)
        if stop.set:
            print('\n收到 Ctrl-C：取消当前导航，保存已有记录…', flush=True)
    except ExternalShutdownException:
        print('\nROS 已关闭：停止巡检，保存已有记录…', flush=True)
    finally:
        node.request_stop()
        # 收尾期间继续转执行器：后台线程要靠它拿到 Nav2 对目标的应答，才能把已经发出去的目标取消掉
        deadline = time.monotonic() + SHUTDOWN_TIMEOUT_S
        while worker.is_alive() and time.monotonic() < deadline:
            try:
                executor.spin_once(timeout_sec=0.1)
            except Exception as exc:  # noqa: BLE001 - 执行器已经转不动了：记下原因，只等后台线程把记录写完
                print(f'收尾时执行器出错：{type(exc).__name__}: {exc}', file=sys.stderr)
                worker.join(timeout=SHUTDOWN_TIMEOUT_S)
                break
        executor.remove_node(node)
        executor.shutdown()
        node.destroy_node()
    if not outcome:
        print('巡检线程没有正常结束，结果不完整', file=sys.stderr)
        return 'failed'
    return outcome[0]


def main(args=None) -> int:
    # 不装 rclpy 的信号处理器；Ctrl-C 由 run() 里的 StopFlag 处理
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    status = 'failed'
    try:
        status = run()
    finally:
        if rclpy.ok():
            rclpy.shutdown()
    if status == 'interrupted':
        return EXIT_INTERRUPTED
    return EXIT_OK if status in COMPLETED_STATUSES else EXIT_ERROR


if __name__ == '__main__':
    sys.exit(main())
