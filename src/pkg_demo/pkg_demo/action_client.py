import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from example_interfaces.action import Fibonacci

class FibClient(Node):
    def __init__(self):
        super().__init__('fib_client')
        self.client = ActionClient(self, Fibonacci, 'fibonacci')

    def send(self, order):
      if not self.client.wait_for_server(timeout_sec=5.0):
          self.get_logger().error('动作服务 /fibonacci 未上线')
          return False

      goal = Fibonacci.Goal()
      goal.order = order

      self.send_goal_future = self.client.send_goal_async(
          goal, feedback_callback=self.on_feedback)
      self.send_goal_future.add_done_callback(self.on_goal_response)
      return True

    def on_goal_response(self, future):
      goal_handle = future.result()
      if goal_handle is None:
          self.get_logger().error(f'发送目标失败: {future.exception()}')
          return
      if not goal_handle.accepted:
          self.get_logger().info('目标被服务端拒绝')
          return

      self.get_logger().info('目标已接受')
      self.result_future = goal_handle.get_result_async()
      self.result_future.add_done_callback(self.on_result)

    def on_feedback(self, feedback_msg):
      self.get_logger().info(
          f'反馈: {feedback_msg.feedback.sequence}')

    def on_result(self, future):
      response = future.result()
      self.get_logger().info(f'最终结果: {response.result.sequence}')

def main(args=None):
    rclpy.init(args=args)
    node = FibClient()
    try:
        if node.send(8):
            rclpy.spin(node)      # 反馈/结果回调靠它触发
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
