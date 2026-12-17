"""带重试的到点导航：把 Nav2 的 NavigateToPose 包成一次 go_to() 调用。

go_to() 成功返回 (True, None)，失败返回 (False, 原因)；过程事件通过 on_event 交给调用方记录。
这个模块只负责“把机器人送到某个位姿”，不知道巡检流程。
"""
import time

from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient

from ros2_demo_patrol.pose_utils import waypoint_to_pose_stamped

POLL_INTERVAL_S = 0.02
LATE_RESPONSE_GRACE_S = 2.0   # 被要求停下后，再等 Nav2 应答多久
STATUS_LABELS = {
    GoalStatus.STATUS_SUCCEEDED: '成功',
    GoalStatus.STATUS_CANCELED: '被取消',
    GoalStatus.STATUS_ABORTED: '失败（ABORTED）',
}


def wait_until(predicate, timeout_s: float, stop_requested=None) -> bool:
    """每 20 ms 检查一次 predicate：为真返回 True；超时或调用方要求停止返回 False。"""
    deadline = time.monotonic() + timeout_s
    while not predicate():
        if time.monotonic() >= deadline:
            return False
        if stop_requested is not None and stop_requested():
            return False
        time.sleep(POLL_INTERVAL_S)
    return True


class NavigateToPoseDriver:
    """NavigateToPose 的客户端。go_to() 在工作线程里阻塞等待，回调要由别的线程 spin。"""

    def __init__(self, node, action_name: str = 'navigate_to_pose') -> None:
        self._node = node
        self._client = ActionClient(node, NavigateToPose, action_name)
        self._active_goal = None

    def server_is_ready(self) -> bool:
        return self._client.server_is_ready()

    def cancel_active_goal(self) -> None:
        goal = self._active_goal
        if goal is None:
            return
        try:
            goal.cancel_goal_async()
        except Exception as exc:  # noqa: BLE001 - 取消失败只记日志，调用方已经在收尾
            self._node.get_logger().warning(f'取消导航目标失败：{type(exc).__name__}: {exc}')

    def go_to(self, waypoint, frame_id: str, max_retries: int, navigation_timeout_s: float,
              server_wait_timeout_s: float, on_event, stop_requested) -> tuple[bool, str | None]:
        reason = '未知导航错误'
        for attempt in range(1, max_retries + 2):
            on_event('navigation_started', waypoint.name, attempt,
                     target={'x': waypoint.x, 'y': waypoint.y, 'yaw': waypoint.yaw})
            started = time.monotonic()
            try:
                ok, reason = self._go_once(waypoint, frame_id, navigation_timeout_s,
                                           server_wait_timeout_s, stop_requested)
            except Exception as exc:  # noqa: BLE001 - 任何异常都算这次失败，并留下原因
                ok, reason = False, f'{type(exc).__name__}: {exc}'
            elapsed = round(time.monotonic() - started, 1)
            if ok:
                on_event('navigation_succeeded', waypoint.name, attempt, elapsed_s=elapsed)
                return True, None
            on_event('navigation_failed', waypoint.name, attempt,
                     reason=reason, elapsed_s=elapsed)
            if stop_requested():
                break
        return False, reason

    def _go_once(self, waypoint, frame_id: str, navigation_timeout_s: float,
                 server_wait_timeout_s: float, stop_requested) -> tuple[bool, str | None]:
        goal = NavigateToPose.Goal()
        goal.pose = waypoint_to_pose_stamped(waypoint, frame_id)
        future = self._client.send_goal_async(goal)
        answered = wait_until(future.done, server_wait_timeout_s, stop_requested)
        if not answered and stop_requested():
            # 目标已经在路上：再等一小会儿，拿到应答就当场取消，不让机器人在没人看管的时候自己走
            answered = wait_until(future.done, LATE_RESPONSE_GRACE_S)
        if not answered:
            # 响应太慢。晚到的“已接受”也必须马上取消，否则机器人会在没人看管的时候自己走
            future.add_done_callback(self._cancel_late_goal)
            if stop_requested():
                return False, '巡检被中断，Nav2 还没应答导航目标'
            return False, '等待 Nav2 接受目标超时'
        try:
            goal_handle = future.result()
        except Exception as exc:  # noqa: BLE001
            return False, f'发送导航目标失败：{type(exc).__name__}: {exc}'
        if not goal_handle.accepted:
            return False, '目标被 Nav2 拒绝'

        self._active_goal = goal_handle
        result_future = goal_handle.get_result_async()
        try:
            if not wait_until(result_future.done, navigation_timeout_s, stop_requested):
                self.cancel_active_goal()
                if stop_requested():
                    return False, '巡检被中断，已取消导航目标'
                return False, f'导航超时（超过 {navigation_timeout_s:g} s），已取消目标'
        finally:
            self._active_goal = None
        try:
            result = result_future.result()
        except Exception as exc:  # noqa: BLE001
            return False, f'获取导航结果失败：{type(exc).__name__}: {exc}'
        if result.status == GoalStatus.STATUS_SUCCEEDED:
            return True, None
        label = STATUS_LABELS.get(result.status, f'status={result.status}')
        error_code = getattr(result.result, 'error_code', 0)
        return False, f'导航没有完成：{label}' + (f'，error_code={error_code}' if error_code else '')

    def _cancel_late_goal(self, future) -> None:
        try:
            goal_handle = future.result()
        except Exception as exc:  # noqa: BLE001
            self._node.get_logger().warning(f'导航目标的应答异常：{type(exc).__name__}: {exc}')
            return
        if goal_handle.accepted:
            self._node.get_logger().warning('Nav2 很晚才接受目标，已取消，避免机器人无人看管时移动')
            goal_handle.cancel_goal_async()
