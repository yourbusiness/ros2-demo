"""关卡 08：让小海龟画一个正方形（直行 + 原地转 90°）。"""
import math

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from turtlesim.msg import Pose


class TurtleSquare(Node):
    """状态机：drive（直行一条边）<-> turn（原地转 90°）。"""

    def __init__(self):
        super().__init__('turtle_square')
        self.declare_parameter('side_length', 2.0)
        self.declare_parameter('linear_speed', 1.0)
        self.declare_parameter('angular_gain', 2.0)
        self.declare_parameter('max_angular', 2.0)
        self.declare_parameter('turn_tolerance', 0.02)

        self.side_length = self.get_parameter('side_length').value
        self.linear_speed = self.get_parameter('linear_speed').value
        self.angular_gain = self.get_parameter('angular_gain').value
        self.max_angular = self.get_parameter('max_angular').value
        self.turn_tolerance = self.get_parameter('turn_tolerance').value

        self.pub = self.create_publisher(Twist, '/turtle1/cmd_vel', 10)
        self.sub = self.create_subscription(
            Pose, '/turtle1/pose', self.on_pose, 10)

        self.pose = None
        self.phase = 'drive'
        self.segment_start = None
        self.turn_target = None
        self.corners_done = 0
        self.finished = False

        self.timer = self.create_timer(0.1, self.run)

    def on_pose(self, msg):
        """订阅回调：只保存最新位姿。"""
        self.pose = msg

    @staticmethod
    def normalize(angle):
        """把角度归一化到 [-pi, pi]。"""
        return math.atan2(math.sin(angle), math.cos(angle))

    def run(self):
        """每 0.1 秒根据当前状态发一次速度。"""
        cmd = Twist()
        if self.pose is None or self.finished:
            self.pub.publish(cmd)
            return

        if self.phase == 'drive':
            if self.segment_start is None:
                self.segment_start = (self.pose.x, self.pose.y)

            dx = self.pose.x - self.segment_start[0]
            dy = self.pose.y - self.segment_start[1]
            if math.hypot(dx, dy) >= self.side_length:
                # 一条边走完，准备左转 90°
                self.get_logger().info(
                    f'完成第 {self.corners_done + 1} 条边，开始转向')
                self.phase = 'turn'
                self.turn_target = self.normalize(
                    self.pose.theta + math.pi / 2.0)
            else:
                cmd.linear.x = self.linear_speed
        else:
            error = self.normalize(self.turn_target - self.pose.theta)
            if abs(error) < self.turn_tolerance:
                self.corners_done += 1
                if self.corners_done >= 4:
                    self.finished = True
                    self.get_logger().info('正方形完成')
                else:
                    self.phase = 'drive'
                    self.segment_start = (self.pose.x, self.pose.y)
            else:
                cmd.angular.z = self.angular_gain * error
                cmd.angular.z = max(
                    -self.max_angular,
                    min(self.max_angular, cmd.angular.z))

        self.pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = TurtleSquare()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
