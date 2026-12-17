"""关卡 03：加法服务（客户端）。"""
import rclpy
from rclpy.node import Node
from example_interfaces.srv import AddTwoInts


class AddClient(Node):
    """向 add_two_ints 服务异步发送请求。"""

    def __init__(self):
        super().__init__('add_client')
        self.client = self.create_client(AddTwoInts, 'add_two_ints')
        while not self.client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('等待服务上线...')

    def send(self, a, b):
        """发送加法请求（异步，结果在 on_response 里处理）。"""
        req = AddTwoInts.Request()
        req.a = a
        req.b = b
        self.future = self.client.call_async(req)
        self.future.add_done_callback(self.on_response)

    def on_response(self, future):
        """响应回调：打印结果。"""
        self.get_logger().info(f'结果是: {future.result().sum}')


def main(args=None):
    rclpy.init(args=args)
    node = AddClient()
    node.send(100, 200)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
