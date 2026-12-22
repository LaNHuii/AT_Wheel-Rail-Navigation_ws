#!/usr/bin/env python3
"""人物跟随端到端仿真验收程序。

程序使用模拟的人员观测、安全状态和轨道入口估计，验证控制编排、
进轨顺序、轨内跟随、离轨和遥控优先级。
通过本测试只表示仿真接口和逻辑闭环通过，不等同于真实视觉、雷达或电控已验证。
"""

import math
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from gazebo_msgs.msg import ModelStates
from rclpy.node import Node
from std_msgs.msg import Bool, UInt8
from wr_interfaces.action import ExecuteRailTransition
from wr_interfaces.msg import (
    ChassisState,
    LocalSafetyState,
    RailEngagementState,
    RailClampFeedback,
    TrackedPerson,
)


class WorkflowVerifier(Node):
    def __init__(self):
        super().__init__('verify_person_follow_workflow')
        self.target = TrackedPerson()
        self.safety = LocalSafetyState()
        self.chassis = None
        self.engagement = None
        self.command = Twist()
        self.model_pose = None
        self.rail_perception_enabled = False
        self.probe_max_angles = [0.0] * 4
        self.audit_sequence = None
        self.four_confirmed = False
        self.probe_outcomes = set()
        self.create_subscription(
            RailClampFeedback, 'rail_clamp_feedback', self.on_clamp_feedback, 20)
        self.target_publisher = self.create_publisher(TrackedPerson, 'tracked_person', 10)
        self.safety_publisher = self.create_publisher(
            LocalSafetyState, 'local_safety_state', 10)
        self.perception_enable_publisher = self.create_publisher(
            Bool, '/sim/rail_perception_enable', 10)
        self.transition_publisher = self.create_publisher(
            UInt8, 'rail_transition_request', 10)
        self.manual_publisher = self.create_publisher(Bool, 'sim/manual_override', 10)
        self.autonomy_publisher = self.create_publisher(Bool, 'autonomy_enable', 10)
        self.create_subscription(ChassisState, 'chassis_state', self.on_chassis, 20)
        self.create_subscription(
            RailEngagementState, 'rail_engagement_state',
            self.on_engagement, 20)
        self.create_subscription(Twist, 'cmd_vel_chassis', self.on_command, 20)
        self.create_subscription(
            ModelStates, '/gazebo/model_states', self.on_model_states, 20)
        self.timer = self.create_timer(0.05, self.publish_inputs)
        self.configure_clear_follow()

    def on_clamp_feedback(self, message):
        # 只统计夹轨探测期间的实际角度，排除自由路面横移造成的大转角。
        if message.state in (RailClampFeedback.PROBING,
                             RailClampFeedback.PARTIAL_CONTACT,
                             RailClampFeedback.PROBE_CONFIRMED):
            if self.audit_sequence != message.sequence_id:
                self.audit_sequence = message.sequence_id
                self.probe_max_angles = [0.0] * 4
                self.four_confirmed = False
            if message.active_module_mask == 15:
                for index in range(4):
                    self.probe_max_angles[index] = max(
                        self.probe_max_angles[index], abs(message.steering_angle[index]))
                if message.state == RailClampFeedback.PROBE_CONFIRMED:
                    self.four_confirmed = (all(message.contact_confirmed)
                                           and all(t >= 3.0 for t in message.contact_hold_time))
        key = (message.sequence_id, message.state)
        if message.state in (RailClampFeedback.PROBE_CONFIRMED,
                             RailClampFeedback.TIMEOUT, RailClampFeedback.OVERTORQUE,
                             RailClampFeedback.SENSOR_FAULT) and key not in self.probe_outcomes:
            self.probe_outcomes.add(key)
            angles = '/'.join(f'{math.degrees(a):+.1f}' for a in message.steering_angle)
            torques = '/'.join(f'{t:+.2f}' for t in message.steering_torque)
            holds = '/'.join(f'{t:.2f}' for t in message.contact_hold_time)
            self.get_logger().info(
                f'CLAMP AUDIT: seq={message.sequence_id} state={message.state} '
                f'actual_deg={angles} torque_Nm={torques} hold_s={holds}')

    def on_chassis(self, message):
        self.chassis = message

    def on_engagement(self, message):
        self.engagement = message

    def on_command(self, message):
        self.command = message

    def on_model_states(self, message):
        try:
            index = message.name.index('wheel_rail_chassis')
        except ValueError:
            return
        self.model_pose = message.pose[index]

    def observe_for(self, duration, label):
        """保持当前工况一段时间，让 Gazebo 画面可以人工观察。"""
        deadline = time.monotonic() + duration
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
        self.get_logger().info(f'OBSERVED: {label} ({duration:.1f} s)')

    def rail_alignment(self):
        if self.model_pose is None:
            return None, None
        quaternion = self.model_pose.orientation
        yaw = math.atan2(
            2.0 * (quaternion.w * quaternion.z + quaternion.x * quaternion.y),
            1.0 - 2.0 * (quaternion.y * quaternion.y + quaternion.z * quaternion.z))
        return float(self.model_pose.position.y), float(yaw)

    def publish_inputs(self):
        stamp = self.get_clock().now().to_msg()
        self.target.header.stamp = stamp
        self.target.header.frame_id = 'base_link'
        self.safety.header.stamp = stamp
        self.safety.header.frame_id = 'base_link'
        self.target_publisher.publish(self.target)
        self.safety_publisher.publish(self.safety)
        self.perception_enable_publisher.publish(
            Bool(data=self.rail_perception_enabled))

    def configure_clear_follow(self, gap=0.80, longitudinal=None):
        self.target.session_id = 1
        self.target.binding_id = 1
        self.target.tracker_id = 1
        self.target.tracking_state = TrackedPerson.TRACKED
        self.target.activity = TrackedPerson.MOVING
        self.target.position.x = float(max(gap, 0.1))
        self.target.position.y = 0.0
        self.target.nearest_body_distance = float(gap)
        self.target.longitudinal_distance = float(
            gap if longitudinal is None else longitudinal)
        self.target.lateral_offset = 0.0
        self.target.detection_confidence = 1.0
        self.target.identity_confidence = 1.0
        self.target.depth_valid_fraction = 1.0
        self.target.original_target = True
        self.safety.data_fresh = True
        self.safety.emergency_stop = False
        self.safety.forward_path_blocked = False
        self.safety.bypass_active = False
        self.safety.rotation_safe = True
        self.safety.nearest_obstacle_distance = 2.0
        self.safety.suggested_lateral_velocity = 0.0

    def wait_for(self, predicate, timeout, label):
        deadline = time.monotonic() + timeout
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            if predicate():
                self.get_logger().info('PASS: ' + label)
                return
        raise RuntimeError('timeout: ' + label)

    def run(self):
        self.wait_for(lambda: self.chassis is not None, 8.0, 'simulated chassis state available')
        self.wait_for(lambda: self.command.linear.x > 0.02, 8.0, 'free-surface forward follow')

        self.configure_clear_follow(gap=0.10)
        self.wait_for(
            lambda: abs(self.command.linear.x) < 0.005,
            3.0, 'free surface never reverses toward person')

        self.configure_clear_follow(gap=0.80)
        self.safety.forward_path_blocked = True
        self.safety.bypass_active = True
        self.safety.suggested_lateral_velocity = 0.06
        self.wait_for(
            lambda: self.command.linear.y > 0.04 and self.command.linear.x > 0.0,
            3.0, 'bounded free-surface lateral bypass')

        self.configure_clear_follow(gap=1.0)
        self.target.position.x = 1.0
        # 进轨阶段持续发布仿真感知使能，避免启动时 ROS 节点
        # 尚未完成发现时，瞬时的单次消息被丢弃。
        self.rail_perception_enabled = True
        self.wait_for(
            lambda: self.chassis.active_mode == ChassisState.MODE_RAIL_ENTRY,
            15.0, 'behavior tree transfers control to rail entry')
        self.wait_for(
            lambda: self.chassis.active_mode == ChassisState.MODE_ON_RAIL,
            90.0, 'front-pair then four-module clamp entry completes')
        if any(value < math.radians(4.0) for value in self.probe_max_angles):
            raise RuntimeError('夹轨动作可见性未通过：至少一个舵轮实际探测角小于4°')
        if not self.four_confirmed:
            raise RuntimeError('夹轨持续时间未通过：至少一个模块未观察到3秒证据')
        self.get_logger().info('PASS: 四个舵轮实际转动可见，且分别完成3秒夹轨证据')
        lateral, heading = self.rail_alignment()
        if lateral is None:
            raise RuntimeError('Gazebo model pose unavailable at rail engagement')
        if abs(lateral) > 0.015 or abs(heading) > 0.035:
            raise RuntimeError(
                f'rail engagement accepted without geometric alignment: '
                f'lateral={lateral:.3f} m, heading={math.degrees(heading):.2f} deg')
        self.get_logger().info(
            f'PASS: geometric rail alignment lateral={lateral:.3f} m, '
            f'heading={math.degrees(heading):.2f} deg')
        self.observe_for(4.0, '四轮夹轨确认后保持位姿')

        self.configure_clear_follow(gap=0.80, longitudinal=0.80)
        self.wait_for(
            lambda: self.command.linear.x > 0.02 and
            abs(self.command.linear.y) < 0.001 and abs(self.command.angular.z) < 0.001,
            6.0, 'rail forward longitudinal follow')
        self.observe_for(6.0, '保持夹轨的轨内前进')

        self.configure_clear_follow(gap=0.10, longitudinal=0.10)
        self.wait_for(
            lambda: self.command.linear.x < -0.01 and
            abs(self.command.linear.y) < 0.001 and abs(self.command.angular.z) < 0.001,
            4.0, 'rail low-speed reverse gap keeping')
        self.observe_for(4.0, '保持夹轨的轨内低速倒退')

        # 轨内遥控接管后，重新授权必须根据雷达轨道观测和
        # 四轮夹轨反馈恢复 MODE_ON_RAIL，不能固定切回自由路面。
        self.configure_clear_follow(gap=0.80, longitudinal=0.80)
        self.manual_publisher.publish(Bool(data=True))
        self.wait_for(
            lambda: self.chassis.active_control_source == ChassisState.SOURCE_MANUAL and
            abs(self.command.linear.x) < 0.005,
            4.0, '轨内遥控接管清零自主指令')
        self.manual_publisher.publish(Bool(data=False))
        self.wait_for(
            lambda: self.chassis.active_control_source == ChassisState.SOURCE_NONE,
            3.0, '轨内遥控释放后不自动恢复旧指令')
        for _ in range(5):
            self.autonomy_publisher.publish(Bool(data=True))
            rclpy.spin_once(self, timeout_sec=0.05)
        self.wait_for(
            lambda: self.chassis.active_control_source == ChassisState.SOURCE_AUTONOMOUS and
            self.chassis.active_mode == ChassisState.MODE_ON_RAIL,
            5.0, '四轮夹轨确认后恢复轨内模式')
        self.wait_for(
            lambda: self.command.linear.x > 0.02,
            5.0, '轨内重新授权后恢复纵向跟随')

        self.configure_clear_follow(gap=0.80, longitudinal=0.80)
        self.safety.forward_path_blocked = True
        self.wait_for(
            lambda: abs(self.command.linear.x) < 0.005 and
            abs(self.command.linear.y) < 0.005,
            3.0, 'rail obstacle causes hold without bypass')
        self.observe_for(4.0, '轨内障碍停车')

        self.configure_clear_follow(gap=0.80, longitudinal=0.80)
        request = UInt8()
        request.data = ExecuteRailTransition.Goal.EXIT_FORWARD
        for _ in range(5):
            self.transition_publisher.publish(request)
            rclpy.spin_once(self, timeout_sec=0.05)
        self.wait_for(
            lambda: self.chassis.active_mode == ChassisState.MODE_RAIL_EXIT,
            6.0, 'behavior tree transfers control to forward rail exit')
        self.wait_for(
            lambda: self.chassis.active_mode == ChassisState.MODE_FREE_SURFACE,
            30.0, 'forward rail exit completes')
        # 离开轨道后模拟雷达视野中已无轨道，用于验证恢复自由路面分支。
        self.rail_perception_enabled = False
        self.observe_for(3.0, '离轨后自由路面状态')
        self.wait_for(
            lambda: self.engagement is not None and
            self.engagement.state == RailEngagementState.DISENGAGED,
            3.0, 'rail engagement clears after exit')

        manual = Bool(data=True)
        self.manual_publisher.publish(manual)
        self.wait_for(
            lambda: self.chassis.active_control_source == ChassisState.SOURCE_MANUAL and
            abs(self.command.linear.x) < 0.005,
            4.0, 'remote takeover clears autonomous command')
        self.manual_publisher.publish(Bool(data=False))
        self.wait_for(
            lambda: self.chassis.active_control_source == ChassisState.SOURCE_NONE,
            3.0, 'remote release does not resume old command')

        for _ in range(5):
            self.autonomy_publisher.publish(Bool(data=True))
            rclpy.spin_once(self, timeout_sec=0.05)
        self.wait_for(
            lambda: self.chassis.active_control_source == ChassisState.SOURCE_AUTONOMOUS and
            self.chassis.active_mode == ChassisState.MODE_FREE_SURFACE,
            5.0, '无轨道且夹轨已释放时恢复自由路面模式')
        self.wait_for(
            lambda: self.command.linear.x > 0.02,
            8.0, '自由路面重新授权后恢复人物跟随')


def main(args=None):
    rclpy.init(args=args)
    node = WorkflowVerifier()
    try:
        node.run()
    except Exception as error:
        node.get_logger().error('FAIL: %s' % error)
        node.destroy_node()
        rclpy.shutdown()
        return 1
    node.get_logger().info('ALL PERSON-FOLLOW WORKFLOW CHECKS PASSED')
    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
