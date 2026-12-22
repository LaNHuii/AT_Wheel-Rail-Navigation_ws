#!/usr/bin/env python3
"""轨道直行、舍轮回零和夹轨控制的 ROS 2 节点。

几何、速度、转向限位和夹轨参数位于 config/rail_controller.yaml。
真车电机的最终硬限位、电流限制和故障停机仍由 STM32 执行。
"""

import math

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
from wr_interfaces.msg import (
    ChassisState,
    RailClampCommand,
    RailClampFeedback,
    RailEngagementState,
)
from wr_interfaces.srv import SetRailMode

from .clamp_logic import ClampDetector, OvertorqueDetector, SimulatedProbeFilter
from .swerve_math import calculate_swerve_commands, mixed_axle_speeds


MODULE_NAMES = ('front_left', 'front_right', 'rear_right', 'rear_left')
FREE_SURFACE = 0
RAIL_ENTRY = 1
ON_RAIL = 2
RAIL_EXIT = 3


class RailControllerNode(Node):
    """Rail supervisor; hard current/torque protection remains on the STM32."""

    def __init__(self):
        super().__init__('rail_controller')
        self.auto_centre = self.declare_parameter('centre_stopped_on_ground', False).value
        self.declare_parameter('initial_mode', RAIL_ENTRY)
        self.declare_parameter('roller_radius', 0.040)
        self.declare_parameter('tire_radius', 0.0935)
        self.declare_parameter('module_x', [0.355, 0.355, -0.355, -0.355])
        self.declare_parameter('module_y', [0.335, -0.335, -0.335, 0.335])
        self.declare_parameter('steering_limit', 2.88)
        self.declare_parameter('max_wheel_angular_velocity', 8.0)
        self.declare_parameter('auto_start_probe', False)
        self.declare_parameter('initial_probe_mask', RailClampCommand.ALL_MODULES)
        self.declare_parameter('clamp_max_angle', math.radians(45.0))
        self.declare_parameter('clamp_angular_speed', math.radians(10.0))
        self.declare_parameter('clamp_directions', [-1.0, 1.0, 1.0, -1.0])
        self.declare_parameter('minimum_probe_angle', math.radians(0.5))
        self.declare_parameter('contact_effort_threshold', 1.0)
        self.declare_parameter('contact_effort_jump_threshold', 0.2)
        self.declare_parameter('contact_hold_duration', 3.0)
        self.declare_parameter('contact_velocity_threshold', 0.03)
        self.declare_parameter('contact_confirm_samples', 5)
        self.declare_parameter('hard_effort_limit', 3.0)
        self.declare_parameter('overtorque_confirm_samples', 2)
        self.declare_parameter('clamp_timeout', 12.0)
        self.declare_parameter('limit_settle_time', 0.3)
        self.declare_parameter('command_timeout', 0.25)
        self.declare_parameter('feedback_timeout', 0.20)
        self.declare_parameter('use_chassis_module_feedback', False)
        self.declare_parameter('publish_rate', 50.0)
        self.declare_parameter('simulate_contact', False)
        self.declare_parameter('use_simulated_geometric_contact', False)
        self.declare_parameter('use_simulated_joint_effort', False)
        self.declare_parameter('simulated_feedback_filter_time', 0.12)
        self.centring_correction = False
        self.split_drive = self.declare_parameter('simulated_split_drive',False).value
        self.probe_window = float(self.declare_parameter('simulated_probe_window', 0.).value)
        self.declare_parameter('straighten_after_simulated_contact', False)
        self.declare_parameter(
            'simulated_contact_angles', [math.radians(2.0)] * 4)
        # STAGE_A_VISIBLE_CLAMP
        # 仅仿真使用：接触后先保持 probe 位姿一段时间再上报确认，
        # 让夹轨动作在 Gazebo 与状态面板上肉眼可见。实车保持 0。
        self.declare_parameter('simulation_stage_dwell', 0.0)
        # 仅仿真使用：指定模块永不报告接触，用于验证超时退出。
        # -1 表示没有故障模块。
        self.declare_parameter('simulated_uncontactable_modules', [-1])

        self.roller_radius = float(self.get_parameter('roller_radius').value)
        self.tire_radius = float(self.get_parameter('tire_radius').value)
        self.module_x = tuple(float(value) for value in self.get_parameter('module_x').value)
        self.module_y = tuple(float(value) for value in self.get_parameter('module_y').value)
        self.steering_limit = float(self.get_parameter('steering_limit').value)
        self.max_wheel_angular_velocity = float(
            self.get_parameter('max_wheel_angular_velocity').value)
        self.auto_start_probe = bool(self.get_parameter('auto_start_probe').value)
        self.initial_probe_mask = int(self.get_parameter('initial_probe_mask').value)
        self.max_angle = float(self.get_parameter('clamp_max_angle').value)
        self.clamp_speed = float(self.get_parameter('clamp_angular_speed').value)
        self.clamp_timeout = float(self.get_parameter('clamp_timeout').value)
        self.limit_settle_time = float(self.get_parameter('limit_settle_time').value)
        self.command_timeout = float(self.get_parameter('command_timeout').value)
        self.feedback_timeout = float(self.get_parameter('feedback_timeout').value)
        self.use_chassis_module_feedback = bool(
            self.get_parameter('use_chassis_module_feedback').value)
        self.publish_rate = float(self.get_parameter('publish_rate').value)
        self.simulate_contact = bool(self.get_parameter('simulate_contact').value)
        self.use_simulated_geometric_contact = bool(
            self.get_parameter('use_simulated_geometric_contact').value)
        self.use_simulated_joint_effort = bool(
            self.get_parameter('use_simulated_joint_effort').value)
        self.simulated_feedback_filter_time = float(
            self.get_parameter('simulated_feedback_filter_time').value)
        self.straighten_after_simulated_contact = bool(
            self.get_parameter('straighten_after_simulated_contact').value)
        self.clamp_directions = tuple(
            float(value) for value in self.get_parameter('clamp_directions').value)
        self.simulated_contact_angles = tuple(
            float(value) for value in self.get_parameter('simulated_contact_angles').value)
        # STAGE_A_VISIBLE_CLAMP
        self.simulation_stage_dwell = float(
            self.get_parameter('simulation_stage_dwell').value)
        self.simulated_uncontactable_modules = tuple(
            int(value) for value in
            self.get_parameter('simulated_uncontactable_modules').value
            if 0 <= int(value) <= 3)
        if (
                len(self.clamp_directions) != 4
                or len(self.simulated_contact_angles) != 4
                or len(self.module_x) != 4 or len(self.module_y) != 4):
            raise ValueError('clamp direction and simulated contact lists must be FL,FR,RR,RL')
        if min(
            self.roller_radius, self.tire_radius, self.steering_limit,
            self.max_wheel_angular_velocity, self.max_angle, self.clamp_speed,
            self.clamp_timeout, self.command_timeout, self.feedback_timeout, self.publish_rate,
        ) <= 0.0 or self.limit_settle_time < 0.0:
            raise ValueError('rail controller radii, limits, timeouts, and rates are invalid')
        # STAGE_A_VISIBLE_CLAMP
        if self.simulation_stage_dwell < 0.0:
            raise ValueError('simulation stage dwell must not be negative')

        self.contact_effort_threshold = float(
            self.get_parameter('contact_effort_threshold').value)
        self.contact_hold_duration = float(
            self.get_parameter('contact_hold_duration').value)
        self.detector = ClampDetector(
            effort_threshold=self.contact_effort_threshold,
            effort_jump_threshold=float(
                self.get_parameter('contact_effort_jump_threshold').value),
            velocity_threshold=float(self.get_parameter('contact_velocity_threshold').value),
            minimum_probe_angle=float(self.get_parameter('minimum_probe_angle').value),
            confirmation_samples=int(self.get_parameter('contact_confirm_samples').value),
            confirmation_duration=self.contact_hold_duration,
            latch_contacts=self.simulate_contact and not self.use_simulated_joint_effort,
        )
        self.overtorque_detector = OvertorqueDetector(
            effort_limit=float(self.get_parameter('hard_effort_limit').value),
            confirmation_samples=int(self.get_parameter('overtorque_confirm_samples').value),
        )

        self.positions = [0.0] * 4
        self.velocities = [0.0] * 4
        self.efforts = [0.0] * 4
        self.have_joint_state = [False] * 4
        self.have_effort_state = [False] * 4
        self.feedback_received_at = [self.get_clock().now()] * 4
        self.hold_angles = [0.0] * 4
        self.contact_flags = [False] * 4
        self.previous_loads = [False] * 4
        self.filtered_probe_efforts = [0.0] * 4
        self.filtered_probe_speeds = [0.0] * 4
        self.simulated_geometric_efforts = [0.0] * 4
        self.geometric_feedback_at = None
        self.active_mode = int(self.get_parameter('initial_mode').value)
        self.active_module_mask = 0
        self.clamp_started_at = self.get_clock().now()
        self.last_probe_updated_at = self.clamp_started_at
        self.last_command_at = self.get_clock().now()
        self.command_vx = 0.0
        self.command_vy = 0.0
        self.command_wz = 0.0
        self.failed_reason = ''
        self.feedback_state = RailClampFeedback.IDLE
        self.sequence_id = 0
        self.probe_armed = False
        self.probe_active = False
        self.release_active = False
        self.release_started_at = self.get_clock().now()
        self.release_start_angles = [0.0] * 4
        self.pending_on_rail = False
        self.zero_since = None
        self.probe_sequence = None
        # STAGE_A_VISIBLE_CLAMP：接触确认前的展示停留起点与是否正在停留。
        self.confirm_hold_started_at = None
        self.confirm_hold_active = False

        self.steering_publisher = self.create_publisher(
            Float64MultiArray, 'steering_position_controller/commands', 10)
        self.wheel_publisher = self.create_publisher(
            Float64MultiArray, 'wheel_velocity_controller/commands', 10)
        self.engagement_publisher = self.create_publisher(
            RailEngagementState, 'rail_engagement_state', 10)
        semantic_qos = QoSProfile(depth=1)
        semantic_qos.reliability = ReliabilityPolicy.RELIABLE
        semantic_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        self.clamp_command_publisher = self.create_publisher(
            RailClampCommand, 'rail_clamp_command', semantic_qos)
        self.clamp_feedback_publisher = self.create_publisher(
            RailClampFeedback, 'rail_clamp_feedback', 10)
        self.create_subscription(JointState, 'joint_states', self.on_joint_state, 10)
        self.create_subscription(
            Float64MultiArray, ('/sim/rail_support' if self.use_simulated_joint_effort
                               else '/sim/rail_contact_effort'),
            self.on_simulated_geometric_effort, 10)
        self.create_subscription(ChassisState, 'chassis_state', self.on_chassis_state, 10)
        self.create_subscription(Twist, 'cmd_vel', self.on_command, 10)
        self.create_subscription(
            RailClampCommand, 'rail_clamp_request', self.on_clamp_request, 10)
        self.create_service(SetRailMode, 'set_rail_mode', self.on_set_mode)
        self.timer = self.create_timer(1.0 / self.publish_rate, self.on_timer)

        if self.active_mode == RAIL_ENTRY and self.auto_start_probe:
            self.start_clamp(self.initial_probe_mask)
        self.get_logger().info(
            f'Rail controller ready; clamp signs FL,FR,RR,RL={self.clamp_directions}, '
            f'max={math.degrees(self.max_angle):.1f} deg, simulated_contact={self.simulate_contact}, '
            f'mode={self.active_mode} auto_probe={self.auto_start_probe} '
            f'joint_effort={self.use_simulated_joint_effort} '
            f'limit={self.overtorque_detector.effort_limit:g} Nm'
        )

    @staticmethod
    def selected_indices(module_mask):
        return [index for index in range(4) if module_mask & (1 << index)]

    def next_sequence(self, requested_sequence=0):
        self.sequence_id = (
            int(requested_sequence) if requested_sequence else self.sequence_id + 1)

    def start_clamp(
            self, module_mask, requested_sequence=0,
            max_probe_angle=None, probe_speed=None, timeout=None):
        module_mask &= RailClampCommand.ALL_MODULES
        if not module_mask:
            module_mask = RailClampCommand.ALL_MODULES
        self.next_sequence(requested_sequence)
        if max_probe_angle is not None:
            self.max_angle = min(abs(float(max_probe_angle)), self.steering_limit)
        if probe_speed is not None:
            self.clamp_speed = abs(float(probe_speed))
        if timeout is not None:
            self.clamp_timeout = abs(float(timeout))
        self.pending_on_rail = False
        self.probe_sequence = self.sequence_id
        self.active_mode = RAIL_ENTRY
        self.active_module_mask = module_mask
        self.clamp_started_at = self.get_clock().now()
        self.last_probe_updated_at = self.clamp_started_at
        self.detector.reset()
        self.overtorque_detector.reset()
        self.previous_loads = [False] * 4
        self.filtered_probe_efforts = [0.0] * 4
        self.filtered_probe_speeds = [abs(value) for value in self.velocities]
        window = getattr(self, 'probe_window', 0.)
        self.motion_filter = (SimulatedProbeFilter(window, self.simulated_feedback_filter_time)
                              if window > 0. and self.use_simulated_joint_effort else None)
        self.contact_flags = [False] * 4
        self.hold_angles = list(self.positions)
        self.failed_reason = ''
        self.feedback_state = RailClampFeedback.PROBING
        self.probe_armed = all(
            self.feedback_is_fresh(index) for index in self.selected_indices(module_mask))
        self.probe_active = True
        self.release_active = False
        # STAGE_A_VISIBLE_CLAMP
        self.confirm_hold_started_at = None
        self.confirm_hold_active = False
        self.publish_semantic_command(RailClampCommand.START_PROBE, module_mask)

    def start_release(self, module_mask, requested_sequence=0):
        module_mask &= RailClampCommand.ALL_MODULES
        if not module_mask:
            module_mask = RailClampCommand.ALL_MODULES
        self.next_sequence(requested_sequence)
        self.active_module_mask = module_mask
        # 产品集成路径通过 RailClampCommand 发起离轨释放，并不会调用
        # 本节点的 set_rail_mode 服务。四轮已接合时收到“全轮释放”应
        # 同步进入 RAIL_EXIT，否则释放结束后仍会错误发布
        # FULLY_ENGAGED，造成底盘已回到自由路面但上轨状态仍滞留。
        if (
                module_mask == RailClampCommand.ALL_MODULES
                and self.active_mode == ON_RAIL):
            self.active_mode = RAIL_EXIT
        self.probe_active = False
        self.release_active = True
        self.zero_since = None
        self.pending_on_rail = (
            getattr(self, 'feedback_state', None) == RailClampFeedback.PROBE_CONFIRMED
            and module_mask == RailClampCommand.ALL_MODULES
            and all(getattr(self, 'contact_flags', (False,))))
        self.release_started_at = self.get_clock().now()
        self.release_start_angles = list(self.positions)
        self.failed_reason = ''
        self.feedback_state = RailClampFeedback.RELEASING
        self.publish_semantic_command(RailClampCommand.RELEASE, module_mask)

    def on_clamp_request(self, message):
        if message.action == RailClampCommand.START_PROBE:
            values = (
                message.max_probe_angle,
                message.probe_angular_speed,
                message.timeout)
            if not all(math.isfinite(value) and value > 0.0 for value in values):
                self.get_logger().error('rejected invalid clamp probe parameters')
                return
            self.start_clamp(
                message.module_mask, message.sequence_id,
                message.max_probe_angle, message.probe_angular_speed,
                message.timeout)
        elif message.action == RailClampCommand.RELEASE:
            self.start_release(message.module_mask, message.sequence_id)
        elif message.action == RailClampCommand.HOLD:
            selected = self.selected_indices(message.module_mask)
            for index in selected:
                self.hold_angles[index] = self.positions[index]
            self.publish_semantic_command(
                RailClampCommand.HOLD, message.module_mask)
        elif message.action == RailClampCommand.CANCEL:
            self.next_sequence(message.sequence_id)
            self.active_module_mask = message.module_mask & RailClampCommand.ALL_MODULES
            self.probe_active = False
            self.release_active = False
            self.pending_on_rail = False
            self.feedback_state = RailClampFeedback.CANCELLED
            self.hold_angles = list(self.positions)
            self.publish_semantic_command(
                RailClampCommand.CANCEL, self.active_module_mask)

    def on_joint_state(self, message):
        if self.use_chassis_module_feedback:
            return
        index_by_name = {name: index for index, name in enumerate(message.name)}
        for module_index, module_name in enumerate(MODULE_NAMES):
            joint_index = index_by_name.get(module_name + '_steering_joint')
            if joint_index is None:
                continue
            if (joint_index >= len(message.position) or joint_index >= len(message.velocity)
                    or not math.isfinite(message.position[joint_index])
                    or not math.isfinite(message.velocity[joint_index])):
                self.have_joint_state[module_index] = False
                continue
            self.have_effort_state[module_index] = False
            if joint_index < len(message.position):
                self.positions[module_index] = message.position[joint_index]
                self.have_joint_state[module_index] = True
            if joint_index < len(message.velocity):
                self.velocities[module_index] = message.velocity[joint_index]
            if joint_index < len(message.effort) and math.isfinite(message.effort[joint_index]):
                self.efforts[module_index] = message.effort[joint_index]
                self.have_effort_state[module_index] = True
            self.feedback_received_at[module_index] = self.get_clock().now()

    def on_simulated_geometric_effort(self, message):
        """接收由 Gazebo 实际圆柱/轨道几何接触生成的转矩代理值。"""
        if len(message.data) != 4:
            return
        self.simulated_geometric_efforts = [float(value) for value in message.data]
        self.geometric_feedback_at = self.get_clock().now()

    def on_chassis_state(self, message):
        if not self.use_chassis_module_feedback:
            return
        received_at = self.get_clock().now()
        for module in message.modules:
            index = int(module.module_id)
            if index < 0 or index >= 4:
                continue
            valid = bool(
                module.sample_valid and module.steering_online
                and module.steering_zero_valid)
            self.have_joint_state[index] = valid
            self.have_effort_state[index] = bool(valid and module.steering_torque_valid)
            if not valid:
                continue
            self.positions[index] = float(module.steering_angle)
            self.velocities[index] = float(module.steering_velocity)
            self.efforts[index] = float(module.steering_torque)
            self.feedback_received_at[index] = received_at

    def feedback_is_fresh(self, index, require_effort=False):
        age = (
            self.get_clock().now() - self.feedback_received_at[index]
        ).nanoseconds / 1e9
        valid = self.have_joint_state[index] and age <= self.feedback_timeout
        return valid and (self.have_effort_state[index] if require_effort else True)

    def on_command(self, message):
        values = (message.linear.x, message.linear.y, message.angular.z)
        if not all(math.isfinite(value) for value in values):
            self.get_logger().error('rejected non-finite cmd_vel')
            return
        self.command_vx, self.command_vy, self.command_wz = map(float, values)
        self.last_command_at = self.get_clock().now()

    def on_set_mode(self, request, response):
        requested = int(request.requested_mode)
        if requested not in (FREE_SURFACE, RAIL_ENTRY, ON_RAIL, RAIL_EXIT):
            response.accepted = False
            response.active_mode = self.active_mode
            response.message = 'unknown rail mode'
            return response
        if requested == RAIL_ENTRY:
            self.active_mode = RAIL_ENTRY
            self.failed_reason = ''
            self.feedback_state = RailClampFeedback.IDLE
            self.probe_active = False
            self.release_active = False
        elif requested == ON_RAIL and not all(self.contact_flags):
            response.accepted = False
            response.active_mode = self.active_mode
            response.message = 'ON_RAIL rejected until four contacts are confirmed'
            return response
        elif requested == RAIL_EXIT:
            self.active_mode = RAIL_EXIT
            self.start_release(RailClampCommand.ALL_MODULES)
        else:
            self.active_mode = requested
            if requested == FREE_SURFACE:
                self.hold_angles = [0.0] * 4
                self.contact_flags = [False] * 4
                self.feedback_state = RailClampFeedback.IDLE
                self.probe_active = False
                self.release_active = False
                self.pending_on_rail = False
                self.publish_semantic_command(
                    RailClampCommand.RELEASE, RailClampCommand.ALL_MODULES)
        response.accepted = True
        response.active_mode = self.active_mode
        response.message = 'mode accepted'
        return response

    def publish_semantic_command(self, action, module_mask):
        message = RailClampCommand()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = 'base_link'
        # 协议中同一夹轨任务沿用 task_sequence，ROS 请求回执另有 sequence_id。
        message.sequence_id = self.probe_sequence or self.sequence_id
        message.action = action
        message.module_mask = module_mask
        message.max_probe_angle = self.max_angle
        message.probe_angular_speed = self.clamp_speed
        message.timeout = self.clamp_timeout
        self.clamp_command_publisher.publish(message)

    def publish_commands(self, steering, wheel):
        steering_message = Float64MultiArray()
        steering_message.data = list(steering)
        wheel_message = Float64MultiArray()
        wheel_message.data = list(wheel)
        self.steering_publisher.publish(steering_message)
        self.wheel_publisher.publish(wheel_message)

    def publish_state(self, engagement_state, reason):
        reported_efforts = (
            self.simulated_geometric_efforts
            if (self.simulate_contact and self.use_simulated_geometric_contact
                and not self.use_simulated_joint_effort)
            else self.efforts)
        engagement = RailEngagementState()
        engagement.header.stamp = self.get_clock().now().to_msg()
        engagement.header.frame_id = 'base_link'
        engagement.state = engagement_state
        engagement.confidence = sum(self.contact_flags) / 4.0
        engagement.steering_torque = [float(value) for value in reported_efforts]
        engagement.steering_angle_error = [
            float(target - actual) for target, actual in zip(self.hold_angles, self.positions)
        ]
        engagement.reason = reason
        self.engagement_publisher.publish(engagement)

        feedback = RailClampFeedback()
        feedback.header = engagement.header
        feedback.sequence_id = self.sequence_id
        feedback.state = self.feedback_state
        feedback.active_module_mask = self.active_module_mask
        feedback.contact_confirmed = list(self.contact_flags)
        feedback.steering_angle = [float(value) for value in self.positions]
        feedback.steering_velocity = [float(value) for value in self.velocities]
        feedback.steering_torque = [float(value) for value in reported_efforts]
        feedback.torque_jump = [float(value) for value in self.detector.effort_jumps]
        reported_hold_times = self.detector.hold_times
        feedback.contact_hold_time = [float(value) for value in reported_hold_times]
        feedback.reason = reason
        self.clamp_feedback_publisher.publish(feedback)

    def simulated_detector_inputs(self):
        velocities = list(self.velocities)
        efforts = list(self.efforts)
        if not self.simulate_contact:
            return velocities, efforts
        if self.use_simulated_joint_effort:
            # 温室场景的碰撞标志只确认同侧轮盘碰到目标轨道。
            # 电机转矩和转速始终使用Gazebo物理反馈；接触输入失效则不确认。
            fresh = (self.geometric_feedback_at is not None and
                     (self.get_clock().now() - self.geometric_feedback_at
                      ).nanoseconds / 1e9 <= self.feedback_timeout)
            return velocities, [
                effort if fresh and self.simulated_geometric_efforts[index] > 0.0
                else 0.0 for index, effort in enumerate(efforts)]
        if self.use_simulated_geometric_contact:
            efforts = list(self.simulated_geometric_efforts)
            for index, effort in enumerate(efforts):
                # 圆柱在0°附近落到轨道上只是承重接触，还不是夹轨电机
                # 压紧产生的转矩。必须先向内转过最小探测角，才把几何
                # 接触转换成夹轨转矩跳变，避免把初始接触学成空载基线。
                if abs(self.positions[index]) < self.detector.minimum_probe_angle:
                    efforts[index] = 0.0
                    continue
                if effort >= self.contact_effort_threshold:
                    velocities[index] = 0.0
            return velocities, efforts
        for index, angle in enumerate(self.positions):
            # STAGE_A_VISIBLE_CLAMP：故障演示模块永不满足接触条件。
            if index in self.simulated_uncontactable_modules:
                continue
            if abs(angle) >= self.simulated_contact_angles[index]:
                velocities[index] = 0.0
                efforts[index] = self.contact_effort_threshold * 1.2
        return velocities, efforts

    def fail_clamp(self, reason, state):
        self.failed_reason = reason
        self.feedback_state = state
        self.probe_active = False
        self.release_active = False
        self.pending_on_rail = False
        self.hold_angles = list(self.positions)
        self.publish_semantic_command(RailClampCommand.CANCEL, self.active_module_mask)
        self.get_logger().error(reason)

    def update_entry(self):
        selected = self.selected_indices(self.active_module_mask)
        elapsed = (self.get_clock().now() - self.clamp_started_at).nanoseconds / 1e9
        if (not self.simulate_contact or self.use_simulated_joint_effort) and not all(
                self.feedback_is_fresh(i, require_effort=True) for i in selected):
            if elapsed > 0.5:
                self.fail_clamp(
                    'steering effort feedback missing during clamp probe',
                    RailClampFeedback.SENSOR_FAULT)
            return

        if self.use_simulated_joint_effort and elapsed > 0.5:
            fresh = (self.geometric_feedback_at is not None and
                     (self.get_clock().now() - self.geometric_feedback_at
                      ).nanoseconds / 1e9 <= self.feedback_timeout)
            if not fresh:
                self.fail_clamp('轨道碰撞传感器反馈超时', RailClampFeedback.SENSOR_FAULT)
                return

        if self.use_simulated_joint_effort and any(
                abs(self.positions[i]) > self.max_angle + math.radians(1.) for i in selected):
            self.fail_clamp('measured angle exceeded scan limit + 1 deg', RailClampFeedback.SENSOR_FAULT)
            return
        overtorque = self.overtorque_detector.update(self.efforts)
        if any(overtorque[i] for i in selected):
            names = ','.join(MODULE_NAMES[i] for i in selected if overtorque[i])
            self.fail_clamp(
                f'hard steering torque limit exceeded: {names} seq={self.sequence_id} '
                f'mask={self.active_module_mask} torque_Nm={list(self.efforts)} '
                f'angle_deg={[round(math.degrees(a), 2) for a in self.positions]}',
                RailClampFeedback.OVERTORQUE)
            return

        detector_velocities, detector_efforts = self.simulated_detector_inputs()
        probe_now = self.get_clock().now()
        probe_dt = min(self.feedback_timeout, max(
            0.0, (probe_now - self.last_probe_updated_at).nanoseconds / 1e9))
        self.last_probe_updated_at = probe_now
        if self.motion_filter is not None:
            # 按新鲜关节样本计时。重复样本不能增加接触时间。
            stamp = min(self.feedback_received_at[i].nanoseconds for i in selected)*1e-9
            speeds, efforts, sample_dt = self.motion_filter.update(
                stamp, self.positions, detector_efforts, self.simulated_geometric_efforts)
            self.filtered_probe_speeds, self.filtered_probe_efforts = speeds, efforts
            detector_velocities, detector_efforts = speeds, efforts
        elif self.use_simulated_joint_effort:
            # 低通滤除碰撞求解的高频脉冲，原始转矩仍原样发布；3秒计时
            # 使用滤波后的幅值，过转矩保护在前面直接检查未滤波数据。
            tau = max(0.0, self.simulated_feedback_filter_time)
            alpha = probe_dt / (tau + probe_dt) if tau + probe_dt > 0.0 else 1.0
            for index in range(4):
                self.filtered_probe_efforts[index] += alpha * (
                    abs(detector_efforts[index]) - self.filtered_probe_efforts[index])
                self.filtered_probe_speeds[index] += alpha * (
                    abs(detector_velocities[index]) - self.filtered_probe_speeds[index])
                # 接触失效立即清零，不允许滤波尾迹被当作持续夹紧证据。
                if self.simulated_geometric_efforts[index] <= 0.0:
                    self.filtered_probe_efforts[index] = 0.0
            detector_efforts = list(self.filtered_probe_efforts)
            detector_velocities = list(self.filtered_probe_speeds)
        previous = list(self.contact_flags)
        detected = self.detector.update(
            self.positions, detector_velocities, detector_efforts,
            dt=sample_dt if self.motion_filter is not None else probe_dt)
        loads = self.detector.loads
        self.contact_flags = [
            detected[i] if i in selected else False for i in range(4)]
        # 一旦转矩跳变达到阈值，立即停住该模块并计时3秒；
        # 只有持续成立才会置位 contact_flags。
        for index in selected:
            if loads[index] and not self.previous_loads[index]:
                # 保留当前PID目标中的压紧预载；退回实测角会使转矩立刻卸载。
                if not self.use_simulated_joint_effort:
                    self.hold_angles[index] = self.positions[index]
        self.previous_loads = list(loads)
        for index in selected:
            if self.contact_flags[index] and not previous[index]:
                if not self.use_simulated_joint_effort:
                    self.hold_angles[index] = self.positions[index]
                self.get_logger().info(
                    f'{MODULE_NAMES[index]} clamp contact at '
                    f'{math.degrees(self.positions[index]):.2f} deg')
                # 真实 STM32 只停止当前接触模块；上位机仍根据累积证据
                # 判定是否已完成夹轨。
                self.publish_semantic_command(
                    RailClampCommand.HOLD, 1 << index)

        if all(self.contact_flags[index] for index in selected):
            # STAGE_A_VISIBLE_CLAMP
            # 仿真展示：四轮（或前对）接触后，先保持 probe 位姿 dwell 秒
            # 再上报确认。期间反馈状态保持 PARTIAL_CONTACT，上层状态机
            # 不会提前推进，因此停留是安全的、可中断的。
            if self.simulation_stage_dwell > 0.0:
                if self.confirm_hold_started_at is None:
                    self.confirm_hold_started_at = self.get_clock().now()
                    self.confirm_hold_active = True
                    self.get_logger().info(
                        f'[stage contact_hold] contacts held '
                        f'{self.simulation_stage_dwell:.1f} s '
                        f'before confirmation, mask={self.active_module_mask}')
                held = (
                    self.get_clock().now() - self.confirm_hold_started_at
                ).nanoseconds / 1e9
                if held < self.simulation_stage_dwell:
                    self.hold_angles = list(self.positions)
                    self.feedback_state = RailClampFeedback.PARTIAL_CONTACT
                    return
            self.confirm_hold_active = False
            self.probe_active = False
            self.feedback_state = RailClampFeedback.PROBE_CONFIRMED
            if not self.use_simulated_joint_effort:
                self.hold_angles = list(self.positions)
            if self.active_module_mask == RailClampCommand.FRONT_PAIR:
                self.get_logger().info(
                    '[stage front_confirmed] Front steering modules confirmed rail contact at '
                    + ', '.join(
                        f'{MODULE_NAMES[i]}={math.degrees(self.positions[i]):.1f} deg'
                        for i in selected))
            elif self.active_module_mask == RailClampCommand.ALL_MODULES:
                # 集成路径等待上层 RELEASE 和实际回正。独立旧场景保持原入口。
                if self.auto_start_probe:
                    self.active_mode = ON_RAIL
                    if self.straighten_after_simulated_contact:
                        self.hold_angles = [0.0] * 4
                self.get_logger().info(
                    '[stage final_confirmed] Four steering modules confirmed rail contact at '
                    + ', '.join(
                        f'{MODULE_NAMES[i]}={math.degrees(self.positions[i]):.1f} deg'
                        for i in selected))
            return

        self.feedback_state = (
            RailClampFeedback.PARTIAL_CONTACT
            if any(self.contact_flags[index] for index in selected)
            else RailClampFeedback.PROBING)
        for index in selected:
            if not self.contact_flags[index] and not loads[index]:
                # 转矩候选失效后从当前目标平滑继续，避免按总耗时突然跳到45°。
                probe_angle = min(
                    self.max_angle, abs(self.hold_angles[index]) + self.clamp_speed * probe_dt)
                self.hold_angles[index] = self.clamp_directions[index] * probe_angle

        if elapsed >= self.clamp_timeout:
            missing = ','.join(
                MODULE_NAMES[i] for i in selected if not self.contact_flags[i])
            self.fail_clamp(
                f'clamp ended without requested contacts: {missing}',
                RailClampFeedback.TIMEOUT)

    def update_release(self):
        selected = self.selected_indices(self.active_module_mask)
        elapsed = (
            self.get_clock().now() - self.release_started_at
        ).nanoseconds / 1e9
        for index in selected:
            start_angle = self.release_start_angles[index]
            remaining = max(0.0, abs(start_angle) - elapsed * self.clamp_speed)
            self.hold_angles[index] = math.copysign(remaining, start_angle)
        if elapsed > self.clamp_timeout:
            self.release_active = False
            self.pending_on_rail = False
            self.fail_clamp('steering zero timeout', RailClampFeedback.TIMEOUT)
            return
        zero = all(abs(self.positions[i]) <= math.radians(0.5)
                   and abs(self.velocities[i]) <= 0.03 for i in selected)
        if not zero:
            self.zero_since = None
        elif self.zero_since is None:
            self.zero_since = self.get_clock().now()
        elif (self.get_clock().now() - self.zero_since).nanoseconds >= 100000000:
            for index in selected:
                self.hold_angles[index] = 0.0
                self.contact_flags[index] = False
            self.release_active = False
            self.feedback_state = RailClampFeedback.IDLE
            self.detector.reset()
            self.previous_loads = [False] * 4
            if (
                    self.active_mode == RAIL_EXIT
                    and self.active_module_mask == RailClampCommand.ALL_MODULES):
                self.active_mode = FREE_SURFACE
            elif self.pending_on_rail:
                self.pending_on_rail = False
                self.active_mode = ON_RAIL
            self.probe_sequence = None

    def on_timer(self):
        if not all(self.feedback_is_fresh(index) for index in range(4)):
            self.zero_since = None
            # 启动时 joint_state_broadcaster 可能晚于本节点就绪。
            # 夹轨尚未获得过四轮新鲜反馈时只等待；已正式开始
            # 探测后反馈再中断，才判定为传感器故障并停车。
            if self.probe_active and self.probe_armed and not self.failed_reason:
                self.fail_clamp(
                    'steering feedback became stale during clamp probe',
                    RailClampFeedback.SENSOR_FAULT)
            self.publish_commands(self.positions, [0.0] * 4)
            self.publish_state(
                RailEngagementState.SENSOR_FAULT,
                self.failed_reason or 'waiting for fresh feedback from four steering modules')
            return

        if self.probe_active and not self.probe_armed:
            self.clamp_started_at = self.get_clock().now()
            self.last_probe_updated_at = self.clamp_started_at
            self.hold_angles = list(self.positions)
            self.detector.reset()
            self.overtorque_detector.reset()
            self.probe_armed = True

        if self.probe_active and not self.failed_reason:
            self.update_entry()
            self.publish_commands(self.hold_angles, [0.0] * 4)
            if self.failed_reason:
                state = RailEngagementState.OBSTRUCTED
                reason = self.failed_reason
            elif self.active_mode == ON_RAIL:
                state = RailEngagementState.FULLY_ENGAGED
                reason = 'four independent clamp contacts confirmed'
            elif (
                    self.confirm_hold_active
                    and self.active_module_mask == RailClampCommand.FRONT_PAIR):
                # STAGE_A_VISIBLE_CLAMP：前对已接触并保持，等待确认。
                state = RailEngagementState.FRONT_VERIFIED
                reason = 'front pair in contact; holding before confirmation'
            elif (
                    self.confirm_hold_active
                    and self.active_module_mask == RailClampCommand.ALL_MODULES):
                # STAGE_A_VISIBLE_CLAMP：四轮已接触并保持，等待终验确认。
                state = RailEngagementState.FINAL_VERIFYING
                reason = 'four modules in contact; holding before final confirmation'
            elif self.feedback_state == RailClampFeedback.PROBE_CONFIRMED:
                state = RailEngagementState.FRONT_VERIFIED
                reason = 'front pair independently confirmed; final proof still required'
            elif (
                    self.active_module_mask == RailClampCommand.ALL_MODULES
                    and not self.auto_start_probe):
                # STAGE_A_VISIBLE_CLAMP：后轮上轨后的四轮终验阶段。
                state = RailEngagementState.FINAL_VERIFYING
                reason = 'probing all four modules for final proof'
            else:
                state = RailEngagementState.VERIFYING
                reason = 'probing requested steering modules independently'
            self.publish_state(state, reason)
            return

        if self.failed_reason:
            self.publish_commands(self.hold_angles, [0.0] * 4)
            self.publish_state(RailEngagementState.OBSTRUCTED, self.failed_reason)
            return

        if self.release_active:
            self.update_release()
            self.publish_commands(self.hold_angles, [0.0] * 4)
            state = (
                RailEngagementState.DISENGAGED
                if self.active_mode == FREE_SURFACE else RailEngagementState.VERIFYING)
            self.publish_state(state, 'releasing requested modules toward steering zero')
            return

        if (self.active_mode == RAIL_ENTRY and
                self.feedback_state == RailClampFeedback.PROBE_CONFIRMED):
            self.publish_commands(self.hold_angles, [0.0] * 4)
            self.publish_state(RailEngagementState.VERIFYING, 'awaiting measured zero')
            return

        if self.active_mode == RAIL_ENTRY:
            expired = (
                self.get_clock().now() - self.last_command_at
            ).nanoseconds / 1e9 > self.command_timeout
            if expired:
                steering, wheels = list(self.positions), [0.0] * 4
            elif (self.split_drive and self.active_module_mask==RailClampCommand.FRONT_PAIR
                  and self.feedback_state==RailClampFeedback.IDLE and self.command_vx>0):
                # 前轮已回正并由承轨辊驱动，后轮仍在水泥面。只允许沿轨推进。
                steering=[0.]*4
                wheels=mixed_axle_speeds(self.command_vx,self.roller_radius,self.tire_radius,
                                          self.max_wheel_angular_velocity)
            else:
                steering, wheels = calculate_swerve_commands(
                    self.module_x, self.module_y, self.tire_radius,
                    self.steering_limit, self.max_wheel_angular_velocity,
                    self.command_vx, self.command_vy, self.command_wz,
                    self.positions)
            self.hold_angles = list(steering)
            self.publish_commands(steering, wheels)
            state = (RailEngagementState.ADVANCING_REAR
                     if self.feedback_state == RailClampFeedback.IDLE else RailEngagementState.VERIFYING)
            reason = 'entry under transition supervisor'
            self.publish_state(state, reason)
            return

        if self.active_mode == ON_RAIL:
            expired = (
                self.get_clock().now() - self.last_command_at
            ).nanoseconds / 1e9 > self.command_timeout
            vx = 0.0 if expired else self.command_vx
            wheel_speed = vx / self.roller_radius
            self.publish_commands(self.hold_angles, [wheel_speed] * 4)
            self.publish_state(
                RailEngagementState.FULLY_ENGAGED,
                'four independent clamp contacts confirmed')
            return

        # 自由路面和离轨阶段仍需要把上层 Twist 解算为四模块
        # 舍角与轮速。集成仿真中本节点是唯一的关节命令发布者，
        # 若在 FREE_SURFACE 固定发零，人物跟随只会有上层速度而底盘不会运动。
        expired = (
            self.get_clock().now() - self.last_command_at
        ).nanoseconds / 1e9 > self.command_timeout
        if expired:
            steering, wheels = [0.0] * 4, [0.0] * 4
        else:
            steering, wheels = calculate_swerve_commands(
                self.module_x, self.module_y, self.tire_radius,
                self.steering_limit, self.max_wheel_angular_velocity,
                self.command_vx, self.command_vy, self.command_wz,
                self.positions)
        stopped = max(map(abs, wheels)) < 1.e-6
        if self.auto_centre and stopped:
            steering = [0.0] * 4
        if self.split_drive and self.active_mode==FREE_SURFACE:
            # 仅温室原地纠偏和随后的回正，限制位置 PID 的目标阶跃，减小偏心轮擦地。
            if not stopped:
                self.centring_correction = abs(self.command_vx)<1.e-8
            if (self.centring_correction and not stopped and abs(self.command_wz)<1.e-8
                    and self.steering_limit>=math.pi/2):
                # 纯横移采用固定的同向舵角，避免微小的初始舵角改变左右轮转向。
                steering=[-math.pi/2]*4
                wheels=[math.copysign(abs(v),-self.command_vy) for v in wheels]
            if self.centring_correction:
                errors = [a-b for a,b in zip(steering,self.positions)]
                peak = max(map(abs,errors))
                if peak>.035:
                    scale = min(1., .12/peak)
                    targets = [b+scale*e for b,e in zip(self.positions,errors)]
                    self.publish_commands(targets,[0.]*4)
                    self.publish_state(RailEngagementState.DISENGAGED,'settling correction steering')
                    return
                if stopped:
                    self.centring_correction = False
        self.publish_commands(steering, wheels)
        if self.active_mode == RAIL_EXIT:
            self.publish_state(
                RailEngagementState.VERIFYING,
                'rail exit supervisor controls longitudinal motion')
        else:
            self.publish_state(
                RailEngagementState.DISENGAGED,
                'free-surface swerve motion enabled')


def main():
    rclpy.init()
    node = RailControllerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
