"""关卡 06：TF 监听器，查询 odom -> base_link 的变换。"""
import rclpy
from rclpy.node import Node
from tf2_ros import Buffer, TransformListener


class TFListener(Node):
    """每 0.5 秒查询一次 base_link 在 odom 下的位置。"""

    def __init__(self):
        super().__init__('tf_listener')
        self.buffer = Buffer()
        self.tf_listener = TransformListener(self.buffer, self)
        self.timer = self.create_timer(0.5, self.lookup)

    def lookup(self):
        """查询最新可用变换并打印位置。"""
        try:
            tr = self.buffer.lookup_transform(
                'odom', 'base_link', rclpy.time.Time())
            p = tr.transform.translation
            self.get_logger().info(
                f'机器人在 odom 下: ({p.x:.2f}, {p.y:.2f})')
        except Exception as e:
            self.get_logger().warn(f'变换暂不可用: {e}')


def main(args=None):
    rclpy.init(args=args)
    node = TFListener()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
