"""将Nav2最终速度输出转接到现有底盘速度仲裁器的自由导航输入。"""

import math

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node


def is_finite_twist(message: Twist) -> bool:
    """检查速度命令是否可安全转发。"""
    values = (
        message.linear.x, message.linear.y, message.linear.z,
        message.angular.x, message.angular.y, message.angular.z,
    )
    return all(math.isfinite(value) for value in values)


class CmdVelAdapterNode(Node):
    """隔离Nav2内部话题命名，并拒绝包含非有限数值的速度命令。"""

    def __init__(self):
        super().__init__('nav2_cmd_vel_adapter')
        input_topic = self.declare_parameter('input_topic', 'cmd_vel').value
        output_topic = self.declare_parameter(
            'output_topic', 'cmd_vel_navigation').value
        self._publisher = self.create_publisher(Twist, output_topic, 10)
        self.create_subscription(Twist, input_topic, self._on_cmd_vel, 10)

    def _on_cmd_vel(self, message: Twist) -> None:
        if not is_finite_twist(message):
            self.get_logger().error('拒绝转发包含NaN或Inf的Nav2速度命令。')
            self._publisher.publish(Twist())
            return
        self._publisher.publish(message)


def main(args=None):
    rclpy.init(args=args)
    node = CmdVelAdapterNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
