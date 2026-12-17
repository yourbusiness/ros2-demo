"""关卡 02：发布-订阅对话（Talker & Listener）。"""
import sys

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class Talker(Node):
    """发布者：按固定频率向话题发布字符串消息。"""

    def __init__(self):
        super().__init__('talker')
        self.declare_parameter('topic', 'chatter')
        self.declare_parameter('rate_hz', 1.0)
        topic = self.get_parameter('topic').value
        rate_hz = self.get_parameter('rate_hz').value

        self.pub = self.create_publisher(String, topic, 10)
        self.timer = self.create_timer(1.0 / rate_hz, self.publish_msg)
        self.i = 0

    def publish_msg(self):
        """构造并发布一条消息。"""
        msg = String()
        msg.data = f'Hello World: {self.i}'
        self.pub.publish(msg)
        self.get_logger().info(f'发布: {msg.data}')
        self.i += 1


class Listener(Node):
    """订阅者：收到消息就打印。"""

    def __init__(self):
        super().__init__('listener')
        self.declare_parameter('topic', 'chatter')
        topic = self.get_parameter('topic').value

        self.sub = self.create_subscription(
            String, topic, self.on_msg, 10)

    def on_msg(self, msg):
        """订阅回调：打印收到的消息。"""
        self.get_logger().info(f'收到: {msg.data}')


def main(args=None):
    """按命令行是否带 listen 选择角色：默认发布者，带 listen 为订阅者。"""
    rclpy.init(args=args)
    node = Listener() if 'listen' in sys.argv else Talker()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
