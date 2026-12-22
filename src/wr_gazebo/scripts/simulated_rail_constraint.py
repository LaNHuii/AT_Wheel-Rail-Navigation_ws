#!/usr/bin/env python3
"""在 Gazebo 中模拟夹轨机构产生的横向和航向恢复力。

真车在进轨时由承轨辊、夹轨机构和对准控制共同限制横向偏移；当前 URDF
只用简化圆柱代表承轨辊，无法完整复现这些反力。本节点在前轮进入轨道后
补充纵向牵引、横向居中、航向和横滚恢复力，四轮夹轨后继续保持约束。
这些力只用于 Gazebo 机械等效，不参与实车控制。

调车参数在 physical_rail_clamp.launch.py 中集中设置：
rail_center_y、rail_yaw 为轨道中心和方向；lateral/yaw_kp/kd 为
恢复力与阻尼；max_force/max_torque 限制仿真约束峰值。
"""

import math

import rclpy
from builtin_interfaces.msg import Duration
from gazebo_msgs.msg import EntityState, ModelStates
from geometry_msgs.msg import Quaternion, Twist
from gazebo_msgs.srv import ApplyLinkWrench, SetEntityState
from rclpy.node import Node
from wr_interfaces.msg import ChassisState, RailEngagementState


def clamp(value, limit):
    return max(-limit, min(limit, value))


def yaw_from_quaternion(quaternion):
    sin_yaw = 2.0 * (
        quaternion.w * quaternion.z + quaternion.x * quaternion.y)
    cos_yaw = 1.0 - 2.0 * (
        quaternion.y * quaternion.y + quaternion.z * quaternion.z)
    return math.atan2(sin_yaw, cos_yaw)


def roll_from_quaternion(quaternion):
    sin_roll = 2.0 * (
        quaternion.w * quaternion.x + quaternion.y * quaternion.z)
    cos_roll = 1.0 - 2.0 * (
        quaternion.x * quaternion.x + quaternion.y * quaternion.y)
    return math.atan2(sin_roll, cos_roll)


def pitch_from_quaternion(quaternion):
    value = 2.0 * (
        quaternion.w * quaternion.y - quaternion.z * quaternion.x)
    return math.asin(max(-1.0, min(1.0, value)))


def quaternion_from_rpy(roll, pitch, yaw):
    cr = math.cos(roll * 0.5)
    sr = math.sin(roll * 0.5)
    cp = math.cos(pitch * 0.5)
    sp = math.sin(pitch * 0.5)
    cy = math.cos(yaw * 0.5)
    sy = math.sin(yaw * 0.5)
    return Quaternion(
        x=sr * cp * cy - cr * sp * sy,
        y=cr * sp * cy + sr * cp * sy,
        z=cr * cp * sy - sr * sp * cy,
        w=cr * cp * cy + sr * sp * sy)


def wrap_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


class SimulatedRailConstraint(Node):
    """用可调的横向/航向 PD 恢复力补足简化夹轨碰撞模型。"""

    def __init__(self):
        super().__init__('simulated_rail_constraint')
        self.declare_parameter('model_name', 'wheel_rail_chassis')
        # Gazebo 会把固定连接到 base_footprint 的 base_link 合并掉，
        # 因此施力目标必须使用 link_states 中实际存在的刚体名称。
        self.declare_parameter(
            'link_name', 'wheel_rail_chassis::base_footprint')
        self.declare_parameter('rail_center_y', 0.0)
        self.declare_parameter('rail_yaw', 0.0)
        self.declare_parameter('lateral_kp', 1800.0)
        self.declare_parameter('lateral_kd', 280.0)
        self.declare_parameter('yaw_kp', 2500.0)
        self.declare_parameter('yaw_kd', 300.0)
        self.declare_parameter('roll_kp', 500.0)
        self.declare_parameter('roll_kd', 120.0)
        self.declare_parameter('max_force', 300.0)
        self.declare_parameter('max_torque', 500.0)
        self.declare_parameter('max_roll_torque', 100.0)
        self.declare_parameter('traction_kp', 220.0)
        self.declare_parameter('max_traction_force', 100.0)
        self.declare_parameter('rail_start_x', -1.45)
        self.declare_parameter('front_reference_x', 0.355)
        self.declare_parameter('command_timeout', 0.3)
        self.declare_parameter('engagement_timeout', 0.3)
        self.declare_parameter('max_lateral_step', 0.005)
        self.declare_parameter('max_yaw_step', 0.010)
        # Gazebo Classic 的 ApplyLinkWrench 服务在本机约 10 Hz 完成一次，
        # 更新率与其匹配可避免大量排队请求和约束脉冲之间出现空档。
        self.declare_parameter('update_rate', 10.0)

        self.model_name = str(self.get_parameter('model_name').value)
        self.link_name = str(self.get_parameter('link_name').value)
        self.rail_center_y = float(self.get_parameter('rail_center_y').value)
        self.rail_yaw = float(self.get_parameter('rail_yaw').value)
        self.lateral_kp = float(self.get_parameter('lateral_kp').value)
        self.lateral_kd = float(self.get_parameter('lateral_kd').value)
        self.yaw_kp = float(self.get_parameter('yaw_kp').value)
        self.yaw_kd = float(self.get_parameter('yaw_kd').value)
        self.roll_kp = float(self.get_parameter('roll_kp').value)
        self.roll_kd = float(self.get_parameter('roll_kd').value)
        self.max_force = float(self.get_parameter('max_force').value)
        self.max_torque = float(self.get_parameter('max_torque').value)
        self.max_roll_torque = float(
            self.get_parameter('max_roll_torque').value)
        self.traction_kp = float(self.get_parameter('traction_kp').value)
        self.max_traction_force = float(
            self.get_parameter('max_traction_force').value)
        self.rail_start_x = float(self.get_parameter('rail_start_x').value)
        self.front_reference_x = float(
            self.get_parameter('front_reference_x').value)
        self.command_timeout = float(
            self.get_parameter('command_timeout').value)
        self.engagement_timeout = float(
            self.get_parameter('engagement_timeout').value)
        self.max_lateral_step = float(
            self.get_parameter('max_lateral_step').value)
        self.max_yaw_step = float(
            self.get_parameter('max_yaw_step').value)
        self.update_rate = float(self.get_parameter('update_rate').value)

        self.pose = None
        self.twist = None
        self.fully_engaged = False
        self.chassis_mode = ChassisState.MODE_FREE_SURFACE
        self.command = Twist()
        self.last_command = self.get_clock().now()
        self.last_engagement = self.get_clock().now()
        self.pending_request = None
        self.pending_state_request = None
        self.warned_unavailable = False

        self.create_subscription(
            ModelStates, '/gazebo/model_states', self.on_model_states, 10)
        self.create_subscription(
            RailEngagementState, '/rail_engagement_state',
            self.on_engagement, 10)
        self.create_subscription(
            ChassisState, '/chassis_state', self.on_chassis, 10)
        self.create_subscription(
            Twist, '/cmd_vel_chassis', self.on_command, 10)
        self.apply_wrench = self.create_client(
            ApplyLinkWrench, '/apply_link_wrench')
        self.set_entity_state = self.create_client(
            SetEntityState, '/gazebo/set_entity_state')
        self.timer = self.create_timer(1.0 / self.update_rate, self.on_timer)
        self.get_logger().info(
            '轮轨物理等效约束已启动，前轮进轨后开始居中，四轮夹轨后持续生效')

    def on_model_states(self, message):
        try:
            index = message.name.index(self.model_name)
        except ValueError:
            return
        self.pose = message.pose[index]
        self.twist = message.twist[index]

    def on_engagement(self, message):
        self.fully_engaged = (
            message.state == RailEngagementState.FULLY_ENGAGED)
        self.last_engagement = self.get_clock().now()

    def on_chassis(self, message):
        self.chassis_mode = int(message.active_mode)

    def on_command(self, message):
        self.command = message
        self.last_command = self.get_clock().now()

    def on_timer(self):
        if self.pending_request is not None and not self.pending_request.done():
            return
        if (
                self.pending_state_request is not None
                and not self.pending_state_request.done()):
            return
        if self.pose is None or self.twist is None:
            return
        engagement_age = (
            self.get_clock().now() - self.last_engagement).nanoseconds / 1e9
        command_age = (
            self.get_clock().now() - self.last_command).nanoseconds / 1e9
        front_x = self.pose.position.x + self.front_reference_x
        traction_active = (
            self.chassis_mode in (
                ChassisState.MODE_RAIL_ENTRY,
                ChassisState.MODE_ON_RAIL,
                ChassisState.MODE_RAIL_EXIT)
            and front_x >= self.rail_start_x
            and command_age <= self.command_timeout)
        # 前轮进入轨道后，简化圆柱碰撞会产生非对称侧向力。
        # 在后轮推进期间继续保持中心线/航向，等效前轮导向
        # 和底盘对齐控制；它不会设置任何车轮接触位。
        constraint_active = traction_active or (
            self.fully_engaged and engagement_age <= self.engagement_timeout)
        if not constraint_active and not traction_active:
            return
        if not self.apply_wrench.service_is_ready():
            if not self.warned_unavailable:
                self.get_logger().warning('等待 Gazebo 施加力服务')
                self.warned_unavailable = True
            return
        if constraint_active and not self.set_entity_state.service_is_ready():
            if not self.warned_unavailable:
                self.get_logger().warning('等待 Gazebo 位姿约束服务')
                self.warned_unavailable = True
            return

        lateral_error = self.pose.position.y - self.rail_center_y
        yaw_error = wrap_angle(
            yaw_from_quaternion(self.pose.orientation) - self.rail_yaw)
        roll_error = roll_from_quaternion(self.pose.orientation)
        longitudinal_force = 0.0
        if traction_active:
            longitudinal_force = clamp(
                self.traction_kp * (
                    self.command.linear.x - self.twist.linear.x),
                self.max_traction_force)
        lateral_force = yaw_torque = roll_torque = 0.0
        if constraint_active:
            # 简化圆柱碰撞无法稳定重现真实夹轨机构的刚性横向/航向
            # 约束，使用小步长位姿约束渐进回正；x/z 和俯仰/横滚均保留。
            state_request = SetEntityState.Request()
            state_request.state = EntityState()
            state_request.state.name = self.model_name
            state_request.state.reference_frame = 'world'
            state_request.state.pose.position.x = self.pose.position.x
            state_request.state.pose.position.y = (
                self.pose.position.y
                - clamp(lateral_error, self.max_lateral_step))
            state_request.state.pose.position.z = self.pose.position.z
            state_request.state.pose.orientation = quaternion_from_rpy(
                roll_error,
                pitch_from_quaternion(self.pose.orientation),
                yaw_from_quaternion(self.pose.orientation)
                - clamp(yaw_error, self.max_yaw_step))
            state_request.state.twist.linear.x = self.twist.linear.x
            state_request.state.twist.linear.z = self.twist.linear.z
            state_request.state.twist.angular.x = self.twist.angular.x
            state_request.state.twist.angular.y = self.twist.angular.y
            self.pending_state_request = self.set_entity_state.call_async(
                state_request)
            roll_torque = clamp(
                -self.roll_kp * roll_error
                - self.roll_kd * self.twist.angular.x,
                self.max_roll_torque)

        request = ApplyLinkWrench.Request()
        request.link_name = self.link_name
        request.reference_frame = 'world'
        request.wrench.force.x = longitudinal_force
        request.wrench.force.y = lateral_force
        request.wrench.torque.x = roll_torque
        request.wrench.torque.z = yaw_torque
        request.duration = Duration(
            sec=0, nanosec=int(1.5e9 / self.update_rate))
        self.pending_request = self.apply_wrench.call_async(request)


def main():
    rclpy.init()
    node = SimulatedRailConstraint()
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
