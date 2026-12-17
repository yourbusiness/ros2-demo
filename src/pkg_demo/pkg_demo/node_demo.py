import rclpy # 导⼊ ROS 2 的 Python 库
from rclpy.node import Node # 导⼊节点基类

delay = 3
class HelloNode(Node): # 继承 Node，定义⾃⼰的节点类
 def __init__(self):
  super().__init__('node_demo') # 节点名字叫 hello_node
  self.get_logger().info('Hello ROS 2!  hello node demo!!!!!!!')
  self.count = 0
  # 创建⼀个定时器：每 1 秒触发⼀次 timer_callback
  self.timer = self.create_timer(delay, self.timer_callback)
 def timer_callback(self):
  self.count += 1
  self.get_logger().info(f'第 {self.count} 次问好：Hello ROS 2!')
def main(args=None):
 rclpy.init(args=args) # 初始化 ROS 2
 node = HelloNode() # 创建节点实例
 rclpy.spin(node) # 让节点持续运⾏（关键！）
 node.destroy_node() # 销毁节点
 rclpy.shutdown() # 关闭 ROS 2
if __name__ == '__main__':
 main()
