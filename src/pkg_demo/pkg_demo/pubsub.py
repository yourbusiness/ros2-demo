import rclpy
from rclpy.node import Node
# from std_msgs.msg import String # 导⼊字符串消息类型
from geometry_msgs.msg import Twist # 导入速度消息类型

class Talker(Node):
 """发布者：每秒往 chatter 话题发⼀条消息"""
 def __init__(self):
  super().__init__('talker')
  # self.pub = self.create_publisher(String, 'chatter', 10)
  self.pub = self.create_publisher(Twist, 'chatter', 10)
  self.timer = self.create_timer(1.0, self.publish_msg)
  self.i = 0
 def publish_msg(self):
  msg = Twist() # 创建速度消息对象
  msg.linear.x = 0.2 # 前进速度，单位 m/s
  msg.angular.z = 0.5 # 转向角速度，单位 rad/s
  self.pub.publish(msg) # 发布！
  self.get_logger().info(
   f'发布: linear.x={msg.linear.x}, angular.z={msg.angular.z}')

  # msg = String() # 创建消息对象
  # msg.data = f'Hello World: {self.i}' # 填充数据
  # self.pub.publish(msg) # 发布！
  # self.get_logger().info(f'发布: {msg.data}')
  self.i += 1

class Listener(Node):
 """订阅者：收到 chatter 消息就打印"""
 def __init__(self):
  super().__init__('listener')
  self.sub = self.create_subscription(
  Twist, 'chatter', self.on_msg, 10)
  # self.sub = self.create_subscription(
  # String, 'chatter', self.on_msg, 10)
 def on_msg(self, msg):
  self.get_logger().info(
  f'收到: linear.x={msg.linear.x}, angular.z={msg.angular.z}')
#  def on_msg(self, msg):
#   self.get_logger().info(f'收到: {msg.data}')
def main(args=None):
 rclpy.init(args=args)
 # 通过命令⾏参数决定跑哪个⻆⾊
 import sys
 node = Listener() if 'listen' in sys.argv else Talker()
 rclpy.spin(node)
 rclpy.shutdown()
