#!/usr/bin/env python3
"""根据 Gazebo 中的真实车体位姿生成仿真轨道入口观测。

该节点只是真实 MID-360S 轨道感知的仿真替身。与早期演示不同，它不会
把横向误差和航向误差固定写成零，而是用车体相对双轨几何中线的实际位姿
计算误差。这样只有车体真正居中、平行后，进轨状态机才允许开始前轮探测。
"""

import math

import rclpy
from gazebo_msgs.msg import ModelStates
from rclpy.node import Node
from std_msgs.msg import Bool
from wr_interfaces.msg import RailEntryEstimate


def wrap_angle(value):
    return math.atan2(math.sin(value), math.cos(value))


def yaw_from_quaternion(quaternion):
    sin_yaw = 2.0 * (
        quaternion.w * quaternion.z + quaternion.x * quaternion.y)
    cos_yaw = 1.0 - 2.0 * (
        quaternion.y * quaternion.y + quaternion.z * quaternion.z)
    return math.atan2(sin_yaw, cos_yaw)


class SimulatedRailPerception(Node):
    """发布由 Gazebo 真值计算的轨道中心、方向和入口距离。"""

    def __init__(self):
        super().__init__('simulated_rail_perception')
        self.declare_parameter('model_name', 'wheel_rail_chassis')
        self.declare_parameter('rail_center_y', 0.0)
        self.declare_parameter('rail_yaw', 0.0)
        self.declare_parameter('rail_spacing', 0.60)
        self.declare_parameter('rail_start_x', -1.45)
        self.declare_parameter('front_reference_x', 0.355)
        self.declare_parameter('visible_length', 5.0)
        self.declare_parameter('publish_rate', 20.0)

        self.model_name = str(self.get_parameter('model_name').value)
        self.rail_center_y = float(self.get_parameter('rail_center_y').value)
        self.rail_yaw = float(self.get_parameter('rail_yaw').value)
        self.rail_spacing = float(self.get_parameter('rail_spacing').value)
        self.rail_start_x = float(self.get_parameter('rail_start_x').value)
        self.front_reference_x = float(
            self.get_parameter('front_reference_x').value)
        self.visible_length = float(self.get_parameter('visible_length').value)
        publish_rate = float(self.get_parameter('publish_rate').value)

        self.pose = None
        self.enabled = False
        self.publisher = self.create_publisher(
            RailEntryEstimate, 'rail_entry_estimate', 10)
        self.create_subscription(
            ModelStates, '/gazebo/model_states', self.on_model_states, 10)
        self.create_subscription(
            Bool, '/sim/rail_perception_enable', self.on_enable, 10)
        self.create_timer(1.0 / publish_rate, self.publish_estimate)
        self.get_logger().info(
            '仿真轨道感知已启动：误差由 Gazebo 中的车体真实位姿计算')

    def on_model_states(self, message):
        try:
            index = message.name.index(self.model_name)
        except ValueError:
            return
        self.pose = message.pose[index]

    def on_enable(self, message):
        self.enabled = bool(message.data)

    def publish_estimate(self):
        message = RailEntryEstimate()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = 'base_link'
        message.rail_spacing = self.rail_spacing
        message.visible_length = self.visible_length
        if self.pose is None:
            message.traversability = RailEntryEstimate.SENSOR_FAULT
            message.confidence = 0.0
            message.reason = '仿真车体位姿尚未就绪'
            self.publisher.publish(message)
            return
        if not self.enabled:
            message.traversability = RailEntryEstimate.NO_RAIL
            message.confidence = 0.0
            message.reason = '当前场景未检测到轨道'
            self.publisher.publish(message)
            return

        vehicle_yaw = yaw_from_quaternion(self.pose.orientation)
        heading_error = wrap_angle(self.rail_yaw - vehicle_yaw)

        # 轨道中心线相对车体的横向误差；轨道在车体左侧为正。
        world_lateral_error = self.rail_center_y - self.pose.position.y
        lateral_error = world_lateral_error * math.cos(vehicle_yaw)

        front_world_x = (
            self.pose.position.x
            + self.front_reference_x * math.cos(vehicle_yaw))
        entry_distance = self.rail_start_x - front_world_x

        message.entry_pose.pose.position.x = float(entry_distance)
        message.entry_pose.pose.position.y = float(lateral_error)
        message.entry_pose.pose.orientation.w = 1.0
        message.rail_direction.x = math.cos(heading_error)
        message.rail_direction.y = math.sin(heading_error)
        message.lateral_error = float(lateral_error)
        message.heading_error = float(heading_error)
        message.confidence = 0.98
        message.traversability = RailEntryEstimate.PASSABLE
        self.publisher.publish(message)


def main():
    rclpy.init()
    node = SimulatedRailPerception()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
