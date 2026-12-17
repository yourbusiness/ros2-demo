import time
import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from example_interfaces.action import Fibonacci
from rclpy.executors import MultiThreadedExecutor

class FibServer(Node):
  def __init__(self):
    super().__init__('fib_server')
    self.server = ActionServer(
    self, Fibonacci, 'fibonacci',
    goal_callback=self.goal_cb,
    cancel_callback=self.cancel_cb,
    execute_callback=self.execute)
    self.get_logger().info('Fibonacci 动作服务已就绪')
  def goal_cb(self, goal_request):
    self.get_logger().info(f'收到⽬标 order={goal_request.order}')
    return GoalResponse.ACCEPT # 接受⽬标

  def cancel_cb(self, goal_handle):
    self.get_logger().info('收到取消请求')
    return CancelResponse.ACCEPT # 允许取消

  def execute(self, goal_handle):
    feedback = Fibonacci.Feedback()
    seq = [0, 1]
    for i in range(1, goal_handle.request.order):
      if goal_handle.is_cancel_requested: # 检查是否被抢占
        goal_handle.canceled()
        return Fibonacci.Result()
      seq.append(seq[i] + seq[i - 1])
      # feedback.partial_sequence = seq
      feedback.sequence = seq
      goal_handle.publish_feedback(feedback) # 持续反馈进度
      time.sleep(0.5)
    goal_handle.succeed()
    result = Fibonacci.Result()
    result.sequence = seq
    return result

def main(args=None):
  rclpy.init(args=args)
  node = FibServer()
  executor = MultiThreadedExecutor()
  executor.add_node(node)
  try:
    # rclpy.spin(node)
    executor.spin()
  except KeyboardInterrupt:
    pass
  finally:
    executor.shutdown()
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
  main()
