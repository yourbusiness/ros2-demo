"""关卡 03：加法服务（服务端）。"""
import rclpy
from rclpy.node import Node
from example_interfaces.srv import AddTwoInts


class AddServer(Node):
    """提供 add_two_ints 服务：返回两个整数的和。"""

    def __init__(self):
        super().__init__('add_server')
        # 创建服务端：服务名 add_two_ints，收到请求调用 handle_add
        self.srv = self.create_service(
            AddTwoInts, 'add_two_ints', self.handle_add)
        self.get_logger().info('加法服务已就绪')

    def handle_add(self, request, response):
        """服务回调：填好 response 并返回。"""
        # response.sum = request.a + request.b
        response.sum = request.a * request.b
        self.get_logger().info(
            f'{request.a} + {request.b} = {response.sum}')
        return response  # 必须返回响应！


def main(args=None):
    rclpy.init(args=args)
    node = AddServer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
