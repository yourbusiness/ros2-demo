"""关卡 05：带参数的节点。"""
import rclpy
from rclpy.node import Node


class ParamNode(Node):
    """声明并读取 robot_name / max_speed 两个参数。"""

    def __init__(self):
        super().__init__('param_node')
        # 声明参数：名字、默认值
        self.declare_parameter('robot_name', 'Jarvis')
        self.declare_parameter('max_speed', 1.2)

        name = self.get_parameter('robot_name').value
        speed = self.get_parameter('max_speed').value
        self.get_logger().info(
            f'机器人 {name}，最大速度 {speed} m/s')


def main(args=None):
    rclpy.init(args=args)
    node = ParamNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
