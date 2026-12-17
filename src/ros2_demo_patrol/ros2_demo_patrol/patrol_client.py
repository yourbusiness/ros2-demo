"""关卡 11 · 多点巡检客户端。

逐个访问 patrol_points.yaml 里的航点：
  - 到点后在 /patrol/event 发布 photo:<name>（“拍照”事件）
  - 失败自动重试 max_retries 次，仍失败则跳过，继续下一个点

用法：
  ros2 run ros2_demo_patrol patrol_client
  ros2 run ros2_demo_patrol patrol_client --ros-args \
      -p waypoints_file:=$HOME/Desktop/ros2-demo/src/ros2_demo_patrol/config/patrol_points.yaml
"""

import os

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from nav2_msgs.action import NavigateToPose
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String

from ros2_demo_patrol.patrol_logic import (
    PatrolConfig,
    PatrolStateMachine,
    WaypointConfigError,
    load_patrol_config,
)
from ros2_demo_patrol.pose_utils import waypoint_to_pose_stamped


class PatrolClient(Node):
    """按顺序走完所有航点的动作客户端。"""

    def __init__(self) -> None:
        super().__init__('patrol_client')

        default_file = os.path.join(
            get_package_share_directory('ros2_demo_patrol'),
            'config',
            'patrol_points.yaml',
        )
        self._waypoints_file = self.declare_parameter(
            'waypoints_file', default_file).value
        self._max_retries = self.declare_parameter(
            'max_retries', 1).value
        event_topic = self.declare_parameter(
            'event_topic', 'patrol/event').value
        self._server_wait_timeout = float(self.declare_parameter(
            'server_wait_timeout', 30.0).value)
        feedback_interval = float(self.declare_parameter(
            'feedback_log_interval', 1.0).value)
        self._feedback_log_interval = max(0.1, feedback_interval)

        self._config: PatrolConfig | None = None
        self._state_machine: PatrolStateMachine | None = None
        self._goal_handle = None
        self._last_distance_bucket: int | None = None

        self._client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self._event_publisher = self.create_publisher(
            String, event_topic, 10)

    def start(self) -> bool:
        """读配置、等服务器、发第一个目标。失败返回 False。"""
        try:
            self._config = load_patrol_config(self._waypoints_file)
        except (OSError, WaypointConfigError) as exc:
            self.get_logger().error(f'读取航点配置失败: {exc}')
            return False

        try:
            self._state_machine = PatrolStateMachine(
                self._config.waypoints, max_retries=self._max_retries)
        except ValueError as exc:
            self.get_logger().error(f'参数不合法: {exc}')
            return False

        names = ', '.join(w.name for w in self._config.waypoints)
        self.get_logger().info(
            f'已加载 {len(self._config.waypoints)} 个航点: {names}')

        self.get_logger().info(
            '等待 /navigate_to_pose 服务器'
            f'（最多 {self._server_wait_timeout:.0f} 秒）...')
        if not self._client.wait_for_server(
                timeout_sec=self._server_wait_timeout):
            self.get_logger().error(
                '等待 /navigate_to_pose 超时：'
                '请先启动 Nav2（tb3_nav2.launch.py）')
            return False

        self._send_current_goal()
        return True

    def _send_current_goal(self) -> None:
        waypoint = self._state_machine.current
        if waypoint is None:
            self.get_logger().info('巡检完成：所有航点已处理')
            return

        goal = NavigateToPose.Goal()
        goal.pose = waypoint_to_pose_stamped(
            waypoint, self._config.frame_id)

        self._last_distance_bucket = None
        self.get_logger().info(
            f'前往航点 {waypoint.name} '
            f'({waypoint.x:.2f}, {waypoint.y:.2f}, '
            f'yaw={waypoint.yaw:.2f})')

        future = self._client.send_goal_async(
            goal, feedback_callback=self._on_feedback)
        future.add_done_callback(self._on_goal_response)

    def _on_feedback(self, feedback_msg) -> None:
        remaining = float(feedback_msg.feedback.distance_remaining)
        bucket = int(remaining / self._feedback_log_interval)
        if bucket != self._last_distance_bucket:
            self._last_distance_bucket = bucket
            self.get_logger().info(f'剩余 {remaining:.1f} m')

    def _on_goal_response(self, future) -> None:
        try:
            goal_handle = future.result()
        except Exception as exc:  # noqa: BLE001 - 记录后走失败流程
            self.get_logger().error(f'发送导航目标失败: {exc}')
            self._handle_result(False, f'发送目标失败: {exc}')
            return

        if not goal_handle.accepted:
            self.get_logger().warning('目标被 Nav2 拒绝')
            self._handle_result(False, '目标被拒绝')
            return

        self._goal_handle = goal_handle
        goal_handle.get_result_async().add_done_callback(self._on_result)

    def _on_result(self, future) -> None:
        try:
            status = future.result().status
        except Exception as exc:  # noqa: BLE001 - 记录后走失败流程
            self.get_logger().error(f'获取导航结果失败: {exc}')
            self._handle_result(False, f'获取结果失败: {exc}')
            return

        if status == GoalStatus.STATUS_SUCCEEDED:
            self._announce_arrival()
            self._handle_result(True, None)
            return

        reason = f'导航失败（status={status}）'
        self.get_logger().warning(reason)
        self._handle_result(False, reason)

    def _announce_arrival(self) -> None:
        waypoint = self._state_machine.current
        self.get_logger().info(f'到达航点 {waypoint.name}，拍照')
        self._event_publisher.publish(
            String(data=f'photo:{waypoint.name}'))

    def _handle_result(self, succeeded: bool, reason: str | None) -> None:
        waypoint = self._state_machine.current
        action = self._state_machine.on_result(succeeded)

        if action == PatrolStateMachine.RETRY:
            self.get_logger().warning(
                f'航点 {waypoint.name} 第 '
                f'{self._state_machine.attempts} 次重试')
        elif action == PatrolStateMachine.SKIP:
            self.get_logger().warning(
                f'跳过航点 {waypoint.name}: {reason}')
        elif action == PatrolStateMachine.DONE:
            self.get_logger().info('巡检完成：所有航点已处理')
            return

        self._send_current_goal()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = PatrolClient()
    try:
        if node.start():
            rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        # Ctrl-C 时 rclpy 可能先关闭 context，再抛 ExternalShutdownException；
        # 这里兜住，避免巡检结束时打印一整段 traceback。
        node.get_logger().info('用户中断，停止巡检')
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
