#!/usr/bin/env python3
"""验收分阶段进轨监督器与 Gazebo 关节控制的集成。"""

import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from wr_interfaces.msg import RailClampCommand, RailClampFeedback
from wr_rail_controller.runtime_transition import (
    RuntimeRailTransition,
    RuntimeTransitionConfig,
    RuntimeTransitionInput,
)

from verify_rail_entry_closed_loop import ClosedLoopEntryVerifier


ENTRY_X = -1.0


class StagedEntryVerifier(ClosedLoopEntryVerifier):
    def __init__(self):
        super().__init__()
        self.feedback = None
        self.sequence = 0
        self.request_publisher = self.create_publisher(
            RailClampCommand, '/rail_clamp_request', 10)
        self.create_subscription(
            RailClampFeedback, '/rail_clamp_feedback', self.on_feedback, 10)

    def on_feedback(self, message):
        self.feedback = message

    def publish_request(self, action, module_mask):
        self.sequence += 1
        message = RailClampCommand()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = 'base_link'
        message.sequence_id = self.sequence
        message.action = action
        message.module_mask = module_mask
        message.max_probe_angle = 0.174532925
        message.probe_angular_speed = 0.087266463
        message.timeout = 5.0
        self.request_publisher.publish(message)

    def run_staged_entry(self, timeout):
        # 演示与实车 Action 节点复用同一套 RuntimeRailTransition，
        # 避免验收脚本维护第二套进轨编排器并“自己证明自己”。
        policy = RuntimeRailTransition(
            'enter', RuntimeTransitionConfig(
                alignment_samples=15,
                lateral_tolerance=0.004,
                heading_tolerance=0.010,
                front_probe_entry_x=0.20,
                align_lateral_gain=2.5,
                align_heading_gain=3.0,
                max_align_vy=0.06,
                max_align_wz=0.20,
                approach_speed=0.08,
                rear_advance_speed=0.15,
                rear_advance_distance=0.70,
            ))
        observed_phases = []
        initial_x = self.snapshot()['x']
        end_time = time.monotonic() + timeout
        while time.monotonic() < end_time:
            rclpy.spin_once(self, timeout_sec=0.02)
            state = self.snapshot()
            feedback_state = (
                self.feedback.state if self.feedback else RailClampFeedback.IDLE)
            feedback_mask = (
                self.feedback.active_module_mask if self.feedback else 0)
            contacts = (
                tuple(self.feedback.contact_confirmed)
                if self.feedback else (False, False, False, False))
            longitudinal = state['x'] - ENTRY_X
            result = policy.update(RuntimeTransitionInput(
                estimate_valid=True,
                # Runtime 状态机使用“车体到前轮探测点的剩余距离”；
                # 本 Gazebo 场景以 longitudinal=0.15 m 作为前轮停点。
                entry_x=0.20 + (0.15 - longitudinal),
                lateral_error=-state['y'],
                heading_error=-state['yaw'],
                traversable=True,
                clamp_state=feedback_state,
                clamp_mask=feedback_mask,
                contacts=contacts,
                travelled=max(0.0, state['x'] - initial_x),
            ))
            if not observed_phases or observed_phases[-1] != result.phase:
                observed_phases.append(result.phase)
                print(f'staged entry phase: {result.phase}')
            command = Twist()
            command.linear.x = result.vx
            command.linear.y = result.vy
            command.angular.z = result.wz
            self.publisher.publish(command)
            if result.clamp_action:
                self.publish_request(result.clamp_action, result.module_mask)
            if result.failed:
                return False, observed_phases, 'clamp feedback reported failure'
            if result.done:
                return True, observed_phases, ''
        return False, observed_phases, f'timeout in {policy.phase}'


def main():
    rclpy.init()
    node = StagedEntryVerifier()
    try:
        if not node.wait_until_ready(20.0):
            print('FAIL: Gazebo model/link states unavailable')
            return 1
        node.zero_for(1.0)
        succeeded, phases, reason = node.run_staged_entry(60.0)
        node.zero_for(1.0)
        state = node.snapshot()
        required = {
            'front_probe', 'rear_advance',
            'final_probe', 'confirmed',
        }
        failures = []
        if not succeeded:
            failures.append(reason)
        if not required.issubset(phases):
            failures.append('missing staged phases: ' + ', '.join(sorted(required - set(phases))))
        if min(state['clearances'].values()) <= 0.002:
            clearance_text = ', '.join(
                f'{name}={value * 1000.0:.1f} mm'
                for name, value in state['clearances'].items())
            failures.append(
                'not all four tyres are clear of the concrete after final proof: '
                + clearance_text)
        if failures:
            for failure in failures:
                print(f'FAIL: {failure}')
            return 1
        print('STAGED_RUNTIME_RAIL_ENTRY_VERIFICATION_PASSED')
        return 0
    finally:
        node.publisher.publish(Twist())
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
