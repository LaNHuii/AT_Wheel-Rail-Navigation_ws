#!/usr/bin/env python3
"""验收仿真分阶段夹轨的可见性、阶段顺序与失败退出。

本脚本只订阅状态话题，不参与控制。它回答三个问题：
1. 夹轨动作是否真的可见（接触角足够大、保持时间足够长）；
2. 阶段顺序是否正确（前对探测 → 前对确认 → 后轮上轨/四轮终验 → 全部确认）；
3. 单轮无法接触时是否按超时失败并退出进轨流程。

用法：
  正常夹轨（physical_rail_clamp.launch.py，四轮同时探测）：
    ros2 run wr_gazebo verify_staged_clamp_visibility.py
  单轮故障演示：
    ros2 run wr_gazebo verify_staged_clamp_visibility.py --ros-args -p expect_failure:=true

注意：
- RailClampFeedback 里 ENGAGED 与 PROBE_CONFIRMED 同为 3，前对确认也会置 3。
  因此只有 active_module_mask 为全四轮时才视为夹轨终态。
- 角度统计只取当前夹轨任务选中的模块，且在已出现接触之后，
  否则会把对准阶段舍轮为横移而转到的大角度误当成探测角。
- 本脚本必须在夹轨开始前启动，否则观察不到探测瞬态；
  此时只能用 -p require_transient_observation:=false 做终态验收。
"""

import math
import sys
import time

import rclpy
from rclpy.node import Node
from wr_interfaces.msg import RailClampFeedback, RailEngagementState

TERMINAL_FAILURES = (
    RailClampFeedback.TIMEOUT,
    RailClampFeedback.OVERTORQUE,
    RailClampFeedback.SENSOR_FAULT,
    RailClampFeedback.CANCELLED,
)
FRONT_PAIR_MASK = 0x03
ALL_MODULES_MASK = 0x0F
PROBE_STATES = (
    RailClampFeedback.PROBING,
    RailClampFeedback.PARTIAL_CONTACT,
)
VISIBLE_STATES = PROBE_STATES + (RailClampFeedback.ENGAGED,)

FEEDBACK_NAMES = {
    RailClampFeedback.IDLE: 'IDLE',
    RailClampFeedback.PROBING: 'PROBING',
    RailClampFeedback.PARTIAL_CONTACT: 'PARTIAL_CONTACT',
    RailClampFeedback.ENGAGED: 'PROBE_CONFIRMED',
    RailClampFeedback.TIMEOUT: 'TIMEOUT',
    RailClampFeedback.OVERTORQUE: 'OVERTORQUE',
    RailClampFeedback.SENSOR_FAULT: 'SENSOR_FAULT',
    RailClampFeedback.CANCELLED: 'CANCELLED',
    RailClampFeedback.RELEASING: 'RELEASING',
}
ENGAGEMENT_NAMES = {
    RailEngagementState.UNKNOWN: 'UNKNOWN',
    RailEngagementState.DISENGAGED: 'DISENGAGED',
    RailEngagementState.VERIFYING: 'VERIFYING',
    RailEngagementState.FULLY_ENGAGED: 'FULLY_ENGAGED',
    RailEngagementState.FRONT_PARTIAL: 'FRONT_PARTIAL',
    RailEngagementState.REAR_PARTIAL: 'REAR_PARTIAL',
    RailEngagementState.LEFT_PARTIAL: 'LEFT_PARTIAL',
    RailEngagementState.RIGHT_PARTIAL: 'RIGHT_PARTIAL',
    RailEngagementState.OBSTRUCTED: 'OBSTRUCTED',
    RailEngagementState.SENSOR_FAULT: 'SENSOR_FAULT',
    RailEngagementState.FRONT_VERIFIED: 'FRONT_VERIFIED',
    RailEngagementState.ADVANCING_REAR: 'ADVANCING_REAR',
    RailEngagementState.FINAL_VERIFYING: 'FINAL_VERIFYING',
}


def sequence_text(sequence, names):
    if not sequence:
        return '(未观察到状态变化)'
    return ' -> '.join(names.get(value, str(value)) for value in sequence)


class ClampVisibilityVerifier(Node):
    """记录夹轨状态时间线，并断言动作可见、顺序正确、失败可退出。"""

    def __init__(self):
        super().__init__('verify_staged_clamp_visibility')
        self.declare_parameter('expect_failure', False)
        self.declare_parameter('require_transient_observation', True)
        self.declare_parameter('timeout', 40.0)
        self.declare_parameter('min_visible_angle_deg', 4.0)
        self.declare_parameter('min_hold_time', 0.8)
        self.declare_parameter('max_probe_angle_deg', 10.25)
        self.expect_failure = bool(self.get_parameter('expect_failure').value)
        self.require_transient = bool(
            self.get_parameter('require_transient_observation').value)
        self.timeout = float(self.get_parameter('timeout').value)
        self.min_visible_angle = math.radians(
            float(self.get_parameter('min_visible_angle_deg').value))
        self.min_hold_time = float(self.get_parameter('min_hold_time').value)
        self.max_probe_angle = math.radians(
            float(self.get_parameter('max_probe_angle_deg').value))

        self.feedback = None
        self.engagement = None
        self.samples = []
        self.feedback_sequence = []
        self.engagement_sequence = []
        self.front_pair_confirmed = False
        self.front_pair_hold_seen = False
        self.create_subscription(
            RailClampFeedback, '/rail_clamp_feedback', self.on_feedback, 20)
        self.create_subscription(
            RailEngagementState, '/rail_engagement_state',
            self.on_engagement, 20)

    def on_feedback(self, message):
        if self.feedback is not None and message.state != self.feedback.state:
            self.feedback_sequence.append(message.state)
        self.feedback = message
        if message.state == RailClampFeedback.ENGAGED:
            if message.active_module_mask == FRONT_PAIR_MASK:
                self.front_pair_confirmed = True
        self.samples.append((
            time.monotonic(), message.state, list(message.contact_confirmed),
            [float(value) for value in message.steering_angle],
            int(message.active_module_mask)))

    def on_engagement(self, message):
        if (
                self.engagement is None
                or message.state != self.engagement.state):
            self.engagement_sequence.append(message.state)
        if message.state == RailEngagementState.FRONT_VERIFIED:
            self.front_pair_hold_seen = True
        self.engagement = message

    def is_terminal(self):
        if self.feedback is None:
            return False
        if self.feedback.state in TERMINAL_FAILURES:
            return True
        # 前对确认也会置 ENGAGED(3)，只有全四轮确认才是夹轨终态。
        return (
            self.feedback.state == RailClampFeedback.ENGAGED
            and self.feedback.active_module_mask == ALL_MODULES_MASK)

    def wait_until_terminal(self):
        deadline = time.monotonic() + self.timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.is_terminal():
                # 夹轨反馈与上轨状态由同一定时周期依次发布。故障反馈
                # TIMEOUT 可能先到达，紧随其后的 OBSTRUCTED 仍在 DDS
                # 队列中；继续短暂处理回调，避免把消息到达顺序误判成
                # 产品节点没有传播失败状态。
                if self.expect_failure:
                    settle_deadline = time.monotonic() + 0.5
                    while time.monotonic() < settle_deadline:
                        rclpy.spin_once(self, timeout_sec=0.05)
                        if RailEngagementState.OBSTRUCTED in self.engagement_sequence:
                            break
                return True
        return False

    @staticmethod
    def selected_indices(mask):
        return [index for index in range(4) if mask & (1 << index)]

    def sample_states(self):
        return {state for _stamp, state, _c, _a, _m in self.samples}

    def saw_probe_stage(self):
        return any(state in PROBE_STATES for state in self.sample_states())

    def probe_samples(self):
        """只保留"夹轨进行中且已出现接触"的采样，用于统计探测角与保持时间。"""
        for stamp, state, contacts, angles, mask in self.samples:
            if state not in VISIBLE_STATES:
                continue
            if not any(contacts):
                continue
            selected = self.selected_indices(mask)
            if not selected:
                continue
            yield stamp, angles, selected

    def peak_probe_angle(self):
        peak = 0.0
        for _stamp, angles, selected in self.probe_samples():
            peak = max(peak, max(abs(angles[index]) for index in selected))
        return peak

    def longest_visible_hold(self):
        """统计选中模块同时超过可见角度的最长连续时间。

        必须逐帧遍历：任何"未接触/非探测"的帧都要打断连续段，
        否则前对探测与四轮终验之间的空档会被错误连成一段。
        """
        best = 0.0
        run_start = None
        run_last = None
        for stamp, state, contacts, angles, mask in self.samples:
            selected = self.selected_indices(mask)
            visible = (
                state in VISIBLE_STATES
                and any(contacts)
                and bool(selected)
                and all(abs(angles[index]) >= self.min_visible_angle
                        for index in selected))
            if visible:
                if run_start is None:
                    run_start = stamp
                run_last = stamp
            else:
                if run_start is not None and run_last is not None:
                    best = max(best, run_last - run_start)
                run_start = None
                run_last = None
        if run_start is not None and run_last is not None:
            best = max(best, run_last - run_start)
        return best

    def print_timeline(self):
        print('--- 夹轨状态时间线 ---')
        if not self.samples:
            print('  (无夹轨反馈)')
            return
        origin = self.samples[0][0]
        previous = None
        for stamp, state, contacts, angles, mask in self.samples:
            if mask == 0 and state != RailClampFeedback.ENGAGED:
                continue
            key = (state, tuple(contacts), mask)
            if key == previous:
                continue
            previous = key
            marks = ''.join('●' if value else '○' for value in contacts)
            angle_text = '/'.join(
                f'{math.degrees(value):+.1f}' for value in angles)
            print(
                f'  t={stamp - origin:6.2f}s mask={mask:2d} '
                f'{FEEDBACK_NAMES.get(state, state):<15} '
                f'contacts={marks} angles(FL/FR/RR/RL)={angle_text}')
        print('--- 上轨状态序列 ---')
        print('  ' + sequence_text(self.engagement_sequence, ENGAGEMENT_NAMES))


def evaluate(node):
    """返回 (failures, notes)。"""
    failures = []
    notes = []
    if node.feedback is None:
        return ['没有收到 /rail_clamp_feedback'], notes
    if not node.samples:
        return ['夹轨反馈没有采样数据'], notes

    hold = node.longest_visible_hold()
    peak = node.peak_probe_angle()
    early = node.saw_probe_stage()
    notes.append(f'观察窗口内采样 {len(node.samples)} 帧')
    notes.append(
        f'探测角峰值 / 可见角阈值: {math.degrees(peak):.2f}° / '
        f'{math.degrees(node.min_visible_angle):.2f}°')
    notes.append(f'选中模块同时超阈值的连续时间: {hold:.2f} s')
    notes.append(
        '夹轨状态序列: '
        + sequence_text(node.feedback_sequence, FEEDBACK_NAMES))
    notes.append(
        '上轨状态序列: '
        + sequence_text(node.engagement_sequence, ENGAGEMENT_NAMES))
    if not early:
        notes.append(
            '验证器启动晚于探测阶段，无法核对瞬态可见性；'
            '自动演示请让验证器随场景启动')

    if peak > node.max_probe_angle:
        failures.append(
            f'探测角 {math.degrees(peak):.2f}° 超过限位 '
            f'{math.degrees(node.max_probe_angle):.2f}°')

    if node.expect_failure:
        if node.feedback.state not in TERMINAL_FAILURES:
            failures.append(
                '预期夹轨失败，但终态是 '
                f'{FEEDBACK_NAMES.get(node.feedback.state, node.feedback.state)}')
        if all(node.feedback.contact_confirmed):
            failures.append('预期夹轨失败，但四轮都被判定为接触')
        if RailEngagementState.OBSTRUCTED not in node.engagement_sequence:
            failures.append('失败退出时没有发布 OBSTRUCTED 上轨状态')
        if early and hold < node.min_hold_time * 0.5:
            failures.append(f'失败前的探测动作不可见: 保持仅 {hold:.2f} s')
        return failures, notes

    if node.feedback.state != RailClampFeedback.ENGAGED:
        failures.append(
            '夹轨没有到达确认终态，当前是 '
            f'{FEEDBACK_NAMES.get(node.feedback.state, node.feedback.state)}')
    if node.feedback.active_module_mask != ALL_MODULES_MASK:
        failures.append(
            '夹轨确认没有覆盖全部四个模块，终态 mask='
            f'{node.feedback.active_module_mask}')
    elif not all(node.feedback.contact_confirmed):
        failures.append('四轮接触没有全部独立确认')
    if RailEngagementState.FULLY_ENGAGED not in node.engagement_sequence:
        failures.append('没有发布 FULLY_ENGAGED 上轨状态')

    if early:
        # 只有观察到前对独立确认时，才要求分阶段顺序，
        # 避免把四轮同时探测的入口误判为缺少阶段。
        if node.front_pair_confirmed or node.front_pair_hold_seen:
            notes.append('检测到前对独立确认阶段（分阶段进轨）')
            if RailEngagementState.FRONT_VERIFIED not in node.engagement_sequence:
                failures.append('前对确认后没有发布 FRONT_VERIFIED')
            later = (
                RailEngagementState.ADVANCING_REAR,
                RailEngagementState.FINAL_VERIFYING,
                RailEngagementState.FULLY_ENGAGED,
            )
            if not any(state in node.engagement_sequence for state in later):
                failures.append('前对确认后没有进入后轮上轨或四轮终验阶段')
        if hold < node.min_hold_time:
            failures.append(
                f'夹轨动作不可见: 选中模块同角度保持仅 {hold:.2f} s，'
                f'要求至少 {node.min_hold_time:.2f} s')
    elif node.require_transient:
        failures.append(
            '无法证明夹轨动作可见：验证器未观察到探测阶段，'
            '请与场景同时启动或设置 require_transient_observation:=false')
    return failures, notes


def main():
    rclpy.init()
    node = ClampVisibilityVerifier()
    try:
        completed = node.wait_until_terminal()
        node.print_timeline()
        if not completed:
            print('FAIL: 等待夹轨终态超时')
            return 1
        failures, notes = evaluate(node)
        for note in notes:
            print(f'INFO: {note}')
        if failures:
            for failure in failures:
                print(f'FAIL: {failure}')
            return 1
        if node.expect_failure:
            print('STAGED_CLAMP_FAILURE_EXIT_VERIFICATION_PASSED')
        else:
            print('STAGED_CLAMP_VISIBILITY_VERIFICATION_PASSED')
        return 0
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
