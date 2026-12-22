#!/usr/bin/env python3
"""从标定配置发布固定返航目标位姿。"""

import math

from geometry_msgs.msg import PoseStamped
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool
from .return_events import ReturnEvents


class FixedHomePoseNode(Node):
    def __init__(self):
        super().__init__('fixed_home_pose')
        self.declare_parameter('frame_id', 'map')
        self.declare_parameter('x', 0.0)
        self.declare_parameter('y', 0.0)
        self.declare_parameter('yaw', 0.0)
        self.declare_parameter('publish_rate', 1.0)
        calibrated = self.declare_parameter('calibrated', False).value
        approved_map = self.declare_parameter('approved_map', '').value
        loaded_map = self.declare_parameter('loaded_map', '').value
        self.frame_id = str(self.get_parameter('frame_id').value)
        self.x = float(self.get_parameter('x').value)
        self.y = float(self.get_parameter('y').value)
        self.yaw = float(self.get_parameter('yaw').value)
        publish_rate = float(self.get_parameter('publish_rate').value)
        if self.frame_id != 'map' or publish_rate <= 0.0 or not all(
                math.isfinite(value) for value in (self.x, self.y, self.yaw)):
            raise ValueError('fixed home pose must be finite and expressed in map frame')
        if not calibrated or not approved_map or approved_map != loaded_map:
            self.get_logger().error('固定起点未标定或地图不符，禁止发布返航目标和自动返航请求')
            return
        self.events = ReturnEvents()
        self.request = self.create_publisher(Bool, 'return_home_request', 10)
        for topic in self.events.levels:
            self.create_subscription(Bool, topic,
                lambda msg, name=topic: self.on_event(name, msg), 1)
        qos = rclpy.qos.QoSProfile(
            depth=1,
            reliability=rclpy.qos.ReliabilityPolicy.RELIABLE,
            durability=rclpy.qos.DurabilityPolicy.TRANSIENT_LOCAL)
        self.publisher = self.create_publisher(PoseStamped, 'home_pose', qos)
        self.timer = self.create_timer(1.0 / publish_rate, self.publish_pose)
        self.publish_pose()

    def on_event(self, name, message):
        if self.events.update(name, message.data):
            self.get_logger().info('请求返航，来源 ' + name)
            self.request.publish(Bool(data=True))

    def publish_pose(self):
        message = PoseStamped()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = self.frame_id
        message.pose.position.x = self.x
        message.pose.position.y = self.y
        message.pose.orientation.z = math.sin(0.5 * self.yaw)
        message.pose.orientation.w = math.cos(0.5 * self.yaw)
        self.publisher.publish(message)


def main(args=None):
    rclpy.init(args=args)
    node = FixedHomePoseNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
