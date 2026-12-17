"""关卡 08：小海龟闭环控制（P 控制器 + 多点巡检）。"""
import math

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from turtlesim.msg import Pose


class TurtleAuto(Node):
    """依次走到多个航点，每个航点用 P 控制靠近。"""

    def __init__(self):
        super().__init__('turtle_auto')
        # 控制参数
        self.declare_parameter('linear_gain', 1.5)
        self.declare_parameter('angular_gain', 2.0)
        self.declare_parameter('max_linear', 2.0)
        self.declare_parameter('goal_tolerance', 0.2)
        # 航点列表：x、y 两个数组一一对应
        self.declare_parameter(
            'waypoints_x', [8.0, 2.0, 2.0, 8.0])
        self.declare_parameter(
            'waypoints_y', [8.0, 8.0, 2.0, 2.0])

        self.linear_gain = self.get_parameter('linear_gain').value
        self.angular_gain = self.get_parameter('angular_gain').value
        self.max_linear = self.get_parameter('max_linear').value
        self.goal_tolerance = self.get_parameter('goal_tolerance').value

        waypoints_x = list(self.get_parameter('waypoints_x').value)
        waypoints_y = list(self.get_parameter('waypoints_y').value)
        if len(waypoints_x) != len(waypoints_y):
            self.get_logger().error(
                'waypoints_x 与 waypoints_y 长度不一致')
            self.waypoints = []
        else:
            self.waypoints = list(zip(waypoints_x, waypoints_y))

        self.pub = self.create_publisher(Twist, '/turtle1/cmd_vel', 10)
        self.sub = self.create_subscription(
            Pose, '/turtle1/pose', self.on_pose, 10)
        self.pose = None
        self.index = 0
        # 10 Hz 控制循环
        self.timer = self.create_timer(0.1, self.run)

    def on_pose(self, msg):
        """订阅回调：只保存最新位姿。"""
        self.pose = msg

    def run(self):
        """控制循环：朝当前航点走，到点切换到下一个。"""
        cmd = Twist()
        if self.pose is None or self.index >= len(self.waypoints):
            self.pub.publish(cmd)
            return

        target_x, target_y = self.waypoints[self.index]
        dx = target_x - self.pose.x
        dy = target_y - self.pose.y
        target_angle = math.atan2(dy, dx)

        # 角度误差归一化到 [-pi, pi]，避免绕远路
        angle_error = target_angle - self.pose.theta
        angle_error = math.atan2(
            math.sin(angle_error), math.cos(angle_error))

        distance = math.hypot(dx, dy)

        if distance < self.goal_tolerance:
            self.get_logger().info(
                f'到达第 {self.index + 1} 个航点: '
                f'({target_x:.1f}, {target_y:.1f})')
            self.index += 1
            if self.index >= len(self.waypoints):
                self.get_logger().info('巡检完成')
        else:
            # P 控制：误差越大，输出越大
            cmd.angular.z = self.angular_gain * angle_error
            cmd.linear.x = min(
                self.linear_gain * distance, self.max_linear)

        self.pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = TurtleAuto()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
