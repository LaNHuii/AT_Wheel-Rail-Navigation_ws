#!/usr/bin/env python3
"""进轨/离轨 Action 服务节点。

节点汇集轨道入口估计、夹轨反馈、底盘状态和雷达安全状态，
执行严格顺序的局部过渡状态机。过渡期间速度只发布到 /cmd_vel_transition。
进轨速度、容差和行程位于 config/rail_controller.yaml；夹轨电流/转矩保护由 STM32 完成。
"""

import math
import threading
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from wr_interfaces.action import ExecuteRailTransition
from wr_interfaces.msg import (
    ChassisControlCommand,
    ChassisState,
    LocalSafetyState,
    RailClampCommand,
    RailClampFeedback,
    RailEntryEstimate,
    ReverseExitEvidence,
)

from .runtime_transition import (
    ALIGN,
    APPROACH,
    CLAMP_NONE,
    COMPLETE,
    CONFIRMED,
    EXIT_FORWARD,
    EXIT_RELEASE,
    FAILED,
    FINAL_PROBE, FINAL_RELEASE,
    FRONT_PROBE,
    FRONT_RELEASE,
    REAR_ADVANCE,
    RETRY_RELEASE,
    RuntimeRailTransition,
    RuntimeTransitionConfig,
    RuntimeTransitionInput,
)


from .reverse_exit import ReverseExit, REVERSE


PHASE_CODES = {
    REVERSE: ExecuteRailTransition.Feedback.PHASE_EXITING,
    ALIGN: ExecuteRailTransition.Feedback.PHASE_ALIGN,
    APPROACH: ExecuteRailTransition.Feedback.PHASE_APPROACH,
    FRONT_PROBE: ExecuteRailTransition.Feedback.PHASE_FRONT_PROBE,
    FRONT_RELEASE: ExecuteRailTransition.Feedback.PHASE_FRONT_RELEASE,
    REAR_ADVANCE: ExecuteRailTransition.Feedback.PHASE_REAR_ADVANCE,
    FINAL_RELEASE: ExecuteRailTransition.Feedback.PHASE_FINAL_PROBE,
    FINAL_PROBE: ExecuteRailTransition.Feedback.PHASE_FINAL_PROBE,
    RETRY_RELEASE: ExecuteRailTransition.Feedback.PHASE_ALIGN,
    CONFIRMED: ExecuteRailTransition.Feedback.PHASE_CONFIRMED,
    EXIT_RELEASE: ExecuteRailTransition.Feedback.PHASE_EXITING,
    EXIT_FORWARD: ExecuteRailTransition.Feedback.PHASE_EXITING,
    COMPLETE: ExecuteRailTransition.Feedback.PHASE_CONFIRMED,
    FAILED: ExecuteRailTransition.Feedback.PHASE_FAILED,
}


class RailTransitionNode(Node):
    def __init__(self):
        super().__init__('rail_transition_controller')
        # 过渡参数由 YAML 覆盖。estimate/feedback/chassis_timeout 越小停车越及时，
        # 但网络抖动时更容易误停；调参位置为 config/rail_controller.yaml。
        defaults = RuntimeTransitionConfig()
        for name in defaults.__dataclass_fields__:
            self.declare_parameter(name, getattr(defaults, name))
        self.declare_parameter('estimate_timeout', 0.30)
        self.declare_parameter('feedback_timeout', 0.25)
        self.declare_parameter('chassis_timeout', 0.25)
        self.declare_parameter('control_rate', 20.0)
        self.declare_parameter('clamp_probe_max_angle', math.radians(45.0))
        self.declare_parameter('clamp_probe_speed', math.radians(10.0))
        self.declare_parameter('clamp_probe_timeout', 12.0)
        values = {}
        for name, field in defaults.__dataclass_fields__.items():
            value = self.get_parameter(name).value
            values[name] = int(value) if field.type is int else float(value)
        self.config = RuntimeTransitionConfig(**values)
        self.estimate_timeout = float(self.get_parameter('estimate_timeout').value)
        self.feedback_timeout = float(self.get_parameter('feedback_timeout').value)
        self.chassis_timeout = float(self.get_parameter('chassis_timeout').value)
        self.control_rate = float(self.get_parameter('control_rate').value)
        self.clamp_probe_max_angle = float(
            self.get_parameter('clamp_probe_max_angle').value)
        self.clamp_probe_speed = float(
            self.get_parameter('clamp_probe_speed').value)
        self.clamp_probe_timeout = float(
            self.get_parameter('clamp_probe_timeout').value)
        self.lock = threading.RLock()
        self.reverse_enabled = self.declare_parameter('enable_reverse_exit', False).value
        self.reverse_evidence = None
        self.reserved = False
        self.create_subscription(ReverseExitEvidence, 'reverse_exit_evidence', self.on_reverse, 1)
        self.active_goal = None
        self.machine = None
        self.expected_sequence = None
        self.started_at = 0.0
        self.phase_started_at = 0.0
        self.travelled = 0.0
        self.last_integrated_at = self.get_clock().now().nanoseconds * 1e-9
        self.estimate = None
        self.feedback = None
        self.chassis = None
        self.safety = None
        self.estimate_at = self.feedback_at = self.chassis_at = self.safety_at = float('-inf')
        self.last_output = None
        callback_group = ReentrantCallbackGroup()
        self.velocity_publisher = self.create_publisher(Twist, 'cmd_vel_transition', 10)
        self.clamp_publisher = self.create_publisher(RailClampCommand, 'rail_clamp_request', 10)
        self.control_publisher = self.create_publisher(
            ChassisControlCommand, 'chassis_control_command', 10)
        self.create_subscription(
            RailEntryEstimate,
            'rail_entry_estimate', self.on_estimate, 10,
            callback_group=callback_group)
        self.create_subscription(
            RailClampFeedback, 'rail_clamp_feedback', self.on_feedback, 10,
            callback_group=callback_group)
        self.create_subscription(
            ChassisState, 'chassis_state', self.on_chassis, 10,
            callback_group=callback_group)
        self.create_subscription(
            LocalSafetyState, 'local_safety_state', self.on_safety, 10,
            callback_group=callback_group)
        self.action_server = ActionServer(
            self, ExecuteRailTransition, 'execute_rail_transition', self.execute,
            goal_callback=self.on_goal, cancel_callback=self.on_cancel,
            callback_group=callback_group)
        self.timer = self.create_timer(
            1.0 / self.control_rate, self.on_timer, callback_group=callback_group)

    def on_estimate(self, message):
        with self.lock:
            self.estimate = message
            self.estimate_at = self.get_clock().now().nanoseconds * 1e-9

    def on_feedback(self, message):
        with self.lock:
            self.feedback = message
            self.feedback_at = self.get_clock().now().nanoseconds * 1e-9

    def on_chassis(self, message):
        with self.lock:
            now = self.get_clock().now().nanoseconds * 1e-9
            if self.active_goal is not None and self.chassis is not None:
                dt = min(0.2, max(0.0, now - self.last_integrated_at))
                self.travelled += float(message.measured_twist.linear.x) * dt
            self.last_integrated_at = now
            self.chassis = message
            self.chassis_at = now

    def on_safety(self, message):
        with self.lock:
            self.safety = message
            self.safety_at = self.get_clock().now().nanoseconds * 1e-9

    def on_reverse(self, msg):
        with self.lock:
            self.reverse_evidence = msg
            self.reverse_received = time.monotonic()

    def reverse_snapshot(self):
        msg = self.reverse_evidence
        if msg is None or msg.header.frame_id != 'base_link' or time.monotonic()-self.reverse_received > .2:
            return None, 0
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        if stamp <= 0 or not 0 <= self.get_clock().now().nanoseconds-stamp <= 200_000_000:
            return None, 0
        return msg, stamp

    def on_goal(self, request):
        with self.lock:
            if self.active_goal is not None or self.reserved:
                return GoalResponse.REJECT
            if request.operation == request.EXIT_REVERSE:
                msg, _ = self.reverse_snapshot()
                if (not self.reverse_enabled or msg is None or not msg.rear_observed
                        or not msg.rear_clear or not msg.reference_valid
                        or not msg.surface_feedback_valid or self.chassis is None
                        or self.chassis.active_mode != ChassisState.MODE_ON_RAIL
                        or self.current_input(self.get_clock().now().nanoseconds*1e-9).safety_blocked):
                    return GoalResponse.REJECT
            elif request.operation not in (request.ENTER, request.EXIT_FORWARD):
                return GoalResponse.REJECT
            if not math.isfinite(request.timeout) or request.timeout <= 0.0:
                return GoalResponse.REJECT
            self.reserved = True
            return GoalResponse.ACCEPT

    @staticmethod
    def on_cancel(_goal_handle):
        return CancelResponse.ACCEPT

    def publish_zero(self):
        self.velocity_publisher.publish(Twist())

    def publish_clamp(self, action, mask):
        # 夹轨上位机只给出最大探测角、速度和超时；
        # 单轮接触后停止加角、硬过流与堵转保护必须由 STM32 实时执行。
        # 这些数值待实车标定后应迁入 rail_controller.yaml。
        message = RailClampCommand()
        message.header.stamp = self.get_clock().now().to_msg()
        message.sequence_id = int(time.monotonic_ns() & 0xffffffff)
        self.expected_sequence = message.sequence_id
        message.action = action
        message.module_mask = mask
        message.max_probe_angle = self.clamp_probe_max_angle
        message.probe_angular_speed = self.clamp_probe_speed
        message.timeout = self.clamp_probe_timeout
        self.clamp_publisher.publish(message)

    def request_mode(self, mode):
        message = ChassisControlCommand()
        message.header.stamp = self.get_clock().now().to_msg()
        message.sequence_id = int(time.monotonic_ns() & 0xffffffff)
        message.enable = True
        message.requested_control_source = ChassisControlCommand.SOURCE_AUTONOMOUS
        message.requested_mode = mode
        message.valid_for_ms = 200
        self.control_publisher.publish(message)

    def execute(self, goal_handle):
        # Action 超时或取消时先发零速度，再结束目标，防止保留旧指令。
        request = goal_handle.request
        operation = {request.ENTER: 'enter', request.EXIT_FORWARD: 'exit',
                     request.EXIT_REVERSE: 'reverse'}[request.operation]
        with self.lock:
            self.reserved = False
            self.active_goal = goal_handle
            self.expected_sequence = None
            self.machine = (ReverseExit() if operation == 'reverse'
                            else RuntimeRailTransition(operation, self.config))
            self.started_at = self.get_clock().now().nanoseconds * 1e-9
            self.wall_start = time.monotonic()
            self.travelled = 0.0
            self.last_integrated_at = self.started_at
            self.last_output = None
            self.request_mode(
                ChassisControlCommand.MODE_RAIL_ENTRY
                if operation == 'enter' else ChassisControlCommand.MODE_RAIL_EXIT)
        result = ExecuteRailTransition.Result()
        while rclpy.ok():
            with self.lock:
                output = self.last_output
                elapsed = self.get_clock().now().nanoseconds * 1e-9 - self.started_at
            if goal_handle.is_cancel_requested:
                with self.lock:
                    self.publish_zero()
                    self.publish_clamp(RailClampCommand.CANCEL, RailClampCommand.ALL_MODULES)
                    self.active_goal = None
                    self.machine = None
                goal_handle.canceled()
                result.result_code = result.RESULT_CANCELLED
                result.message = 'transition cancelled and stopped'
                return result
            if max(elapsed, time.monotonic()-self.wall_start) > float(request.timeout):
                with self.lock:
                    self.publish_zero()
                    self.publish_clamp(RailClampCommand.CANCEL, RailClampCommand.ALL_MODULES)
                    self.active_goal = None
                    self.machine = None
                goal_handle.abort()
                result.result_code = result.RESULT_TIMEOUT
                result.message = 'transition timed out'
                return result
            if output is not None:
                feedback = ExecuteRailTransition.Feedback()
                feedback.phase = PHASE_CODES.get(output.phase, feedback.PHASE_IDLE)
                feedback.active_module_mask = int(output.module_mask)
                feedback.message = output.reason or output.phase
                goal_handle.publish_feedback(feedback)
                if output.failed or output.done:
                    self.publish_zero()
                    if output.done:
                        final_mode = (
                            ChassisState.MODE_ON_RAIL if operation == 'enter'
                            else ChassisState.MODE_FREE_SURFACE)
                        self.request_mode(final_mode)
                    else:
                        final_mode = (
                            ChassisState.MODE_RAIL_ENTRY if operation == 'enter'
                            else ChassisState.MODE_RAIL_EXIT)
                    with self.lock:
                        self.active_goal = None
                        self.machine = None
                    result.success = bool(output.done)
                    result.result_code = (
                        result.RESULT_SUCCESS if output.done else result.RESULT_CLAMP_FAILED)
                    result.final_mode = final_mode
                    result.message = output.reason or output.phase
                    if output.done:
                        goal_handle.succeed()
                    else:
                        goal_handle.abort()
                    return result
            time.sleep(0.05)
        self.publish_zero()
        goal_handle.abort()
        result.result_code = result.RESULT_HARDWARE_FAULT
        result.message = 'ROS shutdown'
        return result

    def current_input(self, now):
        # 任一必要反馈过期都按不安全处理，不对缺失数据进行猜测。
        estimate_fresh = self.estimate is not None and 0 <= now - self.estimate_at <= self.estimate_timeout
        feedback_fresh = self.feedback is not None and 0 <= now - self.feedback_at <= self.feedback_timeout
        chassis_fresh = self.chassis is not None and 0 <= now - self.chassis_at <= self.chassis_timeout
        safety_fresh = self.safety is not None and 0 <= now - self.safety_at <= self.feedback_timeout
        data = RuntimeTransitionInput(travelled=self.travelled)
        if estimate_fresh:
            data.estimate_valid = self.estimate.confidence > 0.0
            data.entry_x = float(self.estimate.entry_pose.pose.position.x)
            data.lateral_error = float(self.estimate.lateral_error)
            data.heading_error = float(self.estimate.heading_error)
            data.traversable = self.estimate.traversability == RailEntryEstimate.PASSABLE
        data.feedback_valid = bool(feedback_fresh and self.expected_sequence is not None
                                   and self.feedback.sequence_id == self.expected_sequence)
        if data.feedback_valid:
            data.clamp_state = int(self.feedback.state)
            data.clamp_mask = int(self.feedback.active_module_mask)
            data.contacts = tuple(bool(value) for value in self.feedback.contact_confirmed)
        if safety_fresh:
            data.safety_blocked = bool(
                not self.safety.data_fresh or self.safety.emergency_stop
                or self.safety.forward_path_blocked)
        if (not chassis_fresh or not safety_fresh or not self.chassis.enabled
                or self.chassis.physical_estop or self.chassis.chassis_fault_bits
                or not self.chassis.motor_power_ready
                or self.chassis.active_control_source != ChassisState.SOURCE_AUTONOMOUS):
            data.safety_blocked = True
        return data

    def on_timer(self):
        with self.lock:
            if self.active_goal is None or self.machine is None:
                return
            if self.active_goal.is_cancel_requested or (self.last_output is not None and
                    (self.last_output.done or self.last_output.failed)):
                self.publish_zero()
                return
            now = self.get_clock().now().nanoseconds * 1e-9
            data = self.current_input(now)
            if self.machine.operation == 'reverse':
                msg, stamp = self.reverse_snapshot()
                if (self.chassis is not None and self.chassis.active_mode == ChassisState.MODE_ON_RAIL
                        and not self.machine.sent and now - self.started_at < .5):
                    self.publish_zero()
                    return
                if self.chassis is None or self.chassis.active_mode != ChassisState.MODE_RAIL_EXIT:
                    msg = None
                straight = data.feedback_valid and all(
                    abs(x) < .035 for x in self.feedback.steering_angle) and all(
                    abs(x) < .03 for x in self.feedback.steering_velocity)
                speed = self.chassis.measured_twist.linear.x if self.chassis else math.nan
                output = self.machine.update(data, msg, stamp, speed, straight)
            else:
                output = self.machine.update(data)
            self.last_output = output
            command = Twist()
            command.linear.x = float(output.vx)
            command.linear.y = float(output.vy)
            command.angular.z = float(output.wz)
            self.velocity_publisher.publish(command)
            if output.clamp_action != CLAMP_NONE:
                self.publish_clamp(output.clamp_action, output.module_mask)


def main(args=None):
    rclpy.init(args=args)
    node = RailTransitionNode()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.publish_zero()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
