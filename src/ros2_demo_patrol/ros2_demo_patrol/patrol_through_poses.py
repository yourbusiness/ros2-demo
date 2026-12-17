"""关卡 11 · 挑战 2：用 NavigateThroughPoses 一次发送所有航点。

它把整串航点一次性交给 Nav2，机器人按顺序跑完。
和 patrol_client.py 的区别：中途没有机会插业务逻辑（拍照 / 记录 / 跳过）。

用法：
  ros2 run ros2_demo_patrol patrol_through_poses
"""

import os

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from nav2_msgs.action import NavigateThroughPoses
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node

from ros2_demo_patrol.patrol_logic import (
    WaypointConfigError,
    load_patrol_config,
)
from ros2_demo_patrol.pose_utils import waypoint_to_pose_stamped


class PatrolThroughPoses(Node):
    """把整张路线单一次性交给 Nav2。"""

    def __init__(self) -> None:
        super().__init__('patrol_through_poses')

        default_file = os.path.join(
            get_package_share_directory('ros2_demo_patrol'),
            'config',
            'patrol_points.yaml',
        )
        self._waypoints_file = self.declare_parameter(
            'waypoints_file', default_file).value
        self._server_wait_timeout = float(self.declare_parameter(
            'server_wait_timeout', 30.0).value)
        self._remaining = None

        self._client = ActionClient(
            self, NavigateThroughPoses, 'navigate_through_poses')

    def start(self) -> bool:
        try:
            config = load_patrol_config(self._waypoints_file)
        except (OSError, WaypointConfigError) as exc:
            self.get_logger().error(f'读取航点配置失败: {exc}')
            return False

        self.get_logger().info(
            '等待 /navigate_through_poses 服务器'
            f'（最多 {self._server_wait_timeout:.0f} 秒）...')
        if not self._client.wait_for_server(
                timeout_sec=self._server_wait_timeout):
            self.get_logger().error(
                '等待 /navigate_through_poses 超时：'
                '请先启动 Nav2（tb3_nav2.launch.py）')
            return False

        goal = NavigateThroughPoses.Goal()
        goal.poses = [
            waypoint_to_pose_stamped(waypoint, config.frame_id)
            for waypoint in config.waypoints
        ]
        names = ', '.join(w.name for w in config.waypoints)
        self.get_logger().info(
            f'已加载 {len(config.waypoints)} 个航点，'
            f'一次性发给 Nav2: {names}')

        future = self._client.send_goal_async(
            goal, feedback_callback=self._on_feedback)
        future.add_done_callback(self._on_goal_response)
        return True

    def _on_goal_response(self, future) -> None:
        try:
            goal_handle = future.result()
        except Exception as exc:  # noqa: BLE001 - 记录后停止
            self.get_logger().error(f'发送目标失败: {exc}')
            return

        if not goal_handle.accepted:
            self.get_logger().warning('目标被 Nav2 拒绝')
            return

        self.get_logger().info('目标已接受')
        goal_handle.get_result_async().add_done_callback(self._on_result)

    def _on_feedback(self, feedback_msg) -> None:
        remaining = int(feedback_msg.feedback.number_of_poses_remaining)
        if remaining != self._remaining:
            self._remaining = remaining
            self.get_logger().info(f'还剩 {remaining} 个航点')

    def _on_result(self, future) -> None:
        try:
            status = future.result().status
        except Exception as exc:  # noqa: BLE001 - 记录后停止
            self.get_logger().error(f'获取结果失败: {exc}')
            return

        if status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info('NavigateThroughPoses 完成（status=4）')
        else:
            self.get_logger().warning(
                f'NavigateThroughPoses 失败（status={status}）')


def main(args=None) -> None:
    rclpy.init(args=args)
    node = PatrolThroughPoses()
    try:
        if node.start():
            rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('用户中断')
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
