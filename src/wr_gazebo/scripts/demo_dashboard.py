#!/usr/bin/env python3
"""轮轨人物跟随仿真的轻量状态面板。

本节点只订阅现有状态并输出可读摘要，不参与任务决策或速度控制。
因此丢失面板不会影响机器人的安全停车与模式切换。
"""

import math

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from wr_interfaces.msg import (
    ChassisState,
    LocalSafetyState,
    PersonFollowStatus,
    RailClampFeedback,
    RailEngagementState,
    SwerveState,
)


MODE_NAMES = {
    ChassisState.MODE_FREE_SURFACE: '自由路面',
    ChassisState.MODE_RAIL_ENTRY: '进轨',
    ChassisState.MODE_ON_RAIL: '轨内',
    ChassisState.MODE_RAIL_EXIT: '离轨',
}
SOURCE_NAMES = {
    ChassisState.SOURCE_NONE: '无控制源',
    ChassisState.SOURCE_MANUAL: '遥控',
    ChassisState.SOURCE_AUTONOMOUS: '自主',
    ChassisState.SOURCE_ESTOP: '急停',
}
FOLLOW_NAMES = {
    PersonFollowStatus.IDLE: '空闲',
    PersonFollowStatus.FOLLOWING: '跟随',
    PersonFollowStatus.TARGET_STATIONARY: '目标停止',
    PersonFollowStatus.LOST_WAIT: '丢失等待',
    PersonFollowStatus.SEARCHING: '搜索',
    PersonFollowStatus.WAITING_FOR_TARGET: '等待目标',
    PersonFollowStatus.OBSTACLE_HOLD: '障碍停车',
    PersonFollowStatus.TRANSITION_HOLD: '轮轨切换',
    PersonFollowStatus.SENSOR_HOLD: '传感器停车',
    PersonFollowStatus.HARDWARE_HOLD: '底盘停车',
}
CLAMP_NAMES = {
    RailClampFeedback.IDLE: '空闲',
    RailClampFeedback.PROBING: '探测',
    RailClampFeedback.PARTIAL_CONTACT: '部分接触',
    RailClampFeedback.ENGAGED: '夹轨通过',
    RailClampFeedback.TIMEOUT: '超时',
    RailClampFeedback.OVERTORQUE: '过转矩',
    RailClampFeedback.SENSOR_FAULT: '传感器故障',
    RailClampFeedback.CANCELLED: '已取消',
    RailClampFeedback.RELEASING: '释放中',
}
ENGAGEMENT_NAMES = {
    RailEngagementState.UNKNOWN: '未知',
    RailEngagementState.DISENGAGED: '未上轨',
    RailEngagementState.VERIFYING: '验证中',
    RailEngagementState.FULLY_ENGAGED: '四轮已上轨',
    RailEngagementState.FRONT_VERIFIED: '前轮已验证',
    RailEngagementState.ADVANCING_REAR: '后轮上轨中',
    RailEngagementState.FINAL_VERIFYING: '四轮终验',
    RailEngagementState.OBSTRUCTED: '进轨受阻',
    RailEngagementState.SENSOR_FAULT: '传感器故障',
}


class DemoDashboard(Node):
    """周期显示仿真演示所需的核心状态。"""

    def __init__(self):
        super().__init__('wr_demo_dashboard')
        self.declare_parameter('refresh_rate', 2.0)
        self.chassis = None
        self.follow = None
        self.clamp = None
        self.engagement = None
        self.swerve = None
        self.safety = None
        self.command = Twist()
        self.create_subscription(ChassisState, 'chassis_state', self._set_chassis, 10)
        self.create_subscription(PersonFollowStatus, 'person_follow_status', self._set_follow, 10)
        self.create_subscription(RailClampFeedback, 'rail_clamp_feedback', self._set_clamp, 10)
        self.create_subscription(RailEngagementState, 'rail_engagement_state', self._set_engagement, 10)
        self.create_subscription(SwerveState, 'swerve_state', self._set_swerve, 10)
        self.create_subscription(LocalSafetyState, 'local_safety_state', self._set_safety, 10)
        self.create_subscription(Twist, 'cmd_vel_chassis', self._set_command, 10)
        rate = max(0.2, float(self.get_parameter('refresh_rate').value))
        self.create_timer(1.0 / rate, self._print_status)

    def _set_chassis(self, message):
        self.chassis = message

    def _set_follow(self, message):
        self.follow = message

    def _set_clamp(self, message):
        self.clamp = message

    def _set_engagement(self, message):
        self.engagement = message

    def _set_swerve(self, message):
        self.swerve = message

    def _set_safety(self, message):
        self.safety = message

    def _set_command(self, message):
        self.command = message

    @staticmethod
    def _finite(value, default=0.0):
        return float(value) if math.isfinite(value) else default

    def _print_status(self):
        mode = MODE_NAMES.get(self.chassis.active_mode, '等待底盘') if self.chassis else '等待底盘'
        source = SOURCE_NAMES.get(self.chassis.active_control_source, '未知') if self.chassis else '未知'
        task = FOLLOW_NAMES.get(self.follow.state, '未知') if self.follow else '等待任务'
        if self.chassis and self.chassis.active_mode == ChassisState.MODE_RAIL_ENTRY:
            task = '自动进轨'
        elif self.chassis and self.chassis.active_mode == ChassisState.MODE_RAIL_EXIT:
            task = '自动离轨'
        gap = self._finite(self.follow.measured_gap) if self.follow else 0.0
        desired = self._finite(self.follow.desired_gap) if self.follow else 0.0
        clamp = CLAMP_NAMES.get(self.clamp.state, '未知') if self.clamp else '等待反馈'
        contacts = ''.join('●' if value else '○' for value in self.clamp.contact_confirmed) if self.clamp else '○○○○'
        torque_progress = '等待转矩'
        if self.clamp and len(self.clamp.torque_jump) == 4:
            selected = [
                index for index in range(4)
                if self.clamp.active_module_mask & (1 << index)]
            held = min(
                (self.clamp.contact_hold_time[index] for index in selected),
                default=0.0)
            left_jump = max(self.clamp.torque_jump[0], self.clamp.torque_jump[3])
            right_jump = max(self.clamp.torque_jump[1], self.clamp.torque_jump[2])
            torque_progress = (
                f'转矩跳变L/R={left_jump:.2f}/{right_jump:.2f}, '
                f'双侧保持={min(held, 3.0):.1f}/3.0 s')
        engagement = ENGAGEMENT_NAMES.get(self.engagement.state, '未知') if self.engagement else '等待状态'
        safety = '急停' if self.safety and self.safety.emergency_stop else (
            '障碍' if self.safety and self.safety.forward_path_blocked else (
                '正常' if self.safety and self.safety.data_fresh else '等待数据'))
        angles = '等待数据'
        if self.clamp and len(self.clamp.steering_angle) == 4:
            # 夹轨反馈直接来自joint_states，优先显示实测角，避免显示旧的解算目标。
            angles = '/'.join(
                f'{math.degrees(value):+.1f}°' for value in self.clamp.steering_angle)
        elif self.swerve and len(self.swerve.modules) == 4:
            angles = '/'.join(f'{math.degrees(module.steering_angle):+.0f}°' for module in self.swerve.modules)
        elif self.clamp and len(self.clamp.steering_angle) == 4:
            # 轮轨切换期间轨道控制器接管关节，此时用夹轨反馈显示舵角。
            angles = '/'.join(
                f'{math.degrees(value):+.0f}°' for value in self.clamp.steering_angle)
        velocity = (
            f'vx={self.command.linear.x:+.2f}, vy={self.command.linear.y:+.2f}, '
            f'wz={self.command.angular.z:+.2f}')
        self.get_logger().info(
            f'[DEMO] 模式={mode} | 控制源={source} | 任务={task} | '
            f'跟随距离={gap:.2f}/{desired:.2f} m | 速度({velocity}) | '
            f'舵角FL/FR/RR/RL={angles} | 夹轨={clamp} {contacts} | '
            f'{torque_progress} | '
            f'上轨={engagement} | 安全={safety}')


def main(args=None):
    rclpy.init(args=args)
    node = DemoDashboard()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.destroy_node()
        except KeyboardInterrupt:
            pass
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
