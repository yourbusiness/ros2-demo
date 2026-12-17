"""关卡 06：TF 广播器，发布动态和静态变换。"""
import math

import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster


class TFBroadcaster(Node):
    """发布 odom -> base_link（动态）和 base_link -> laser_frame（静态）。"""

    def __init__(self):
        super().__init__('tf_broadcaster')
        self.br = TransformBroadcaster(self)
        self.static_br = StaticTransformBroadcaster(self)
        self.publish_static_tf()
        self.timer = self.create_timer(0.1, self.broadcast)
        self.t = 0.0

    def publish_static_tf(self):
        """雷达在底盘前方 0.2 m，启动时发布一次即可。"""
        tr = TransformStamped()
        tr.header.stamp = self.get_clock().now().to_msg()
        tr.header.frame_id = 'base_link'
        tr.child_frame_id = 'laser_frame'
        tr.transform.translation.x = 0.2
        tr.transform.translation.y = 0.0
        tr.transform.translation.z = 0.0
        tr.transform.rotation.w = 1.0   # 无旋转
        self.static_br.sendTransform(tr)

    def broadcast(self):
        """按时间参数发布一帧动态变换。"""
        self.t += 0.1
        tr = TransformStamped()
        tr.header.stamp = self.get_clock().now().to_msg()
        tr.header.frame_id = 'odom'       # 父坐标系
        tr.child_frame_id = 'base_link'   # 子坐标系

        # 让机器人在半径 1 m 的圆上运动
        tr.transform.translation.x = 1.0 * math.cos(self.t)
        tr.transform.translation.y = 1.0 * math.sin(self.t)
        tr.transform.translation.z = 0.0
        tr.transform.rotation.w = 1.0     # 无旋转的四元数

        self.br.sendTransform(tr)


def main(args=None):
    rclpy.init(args=args)
    node = TFBroadcaster()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
