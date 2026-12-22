"""自然进轨与离轨的顺序状态机。

进轨顺序固定为：对准、接近、前轮夹轨验证、前轮回正、推进后轮、四轮重新探测、全轮回正。
该流程在执行时独占底盘运动权，不接受跟人追赶速度。
对准容差、速度和行程位于 config/rail_controller.yaml；夹轨转矩阈值待实车标定。
"""

from dataclasses import dataclass


IDLE = 'idle'
ALIGN = 'align'
APPROACH = 'approach'
FRONT_PROBE = 'front_probe'
FRONT_RELEASE = 'front_release'
REAR_ADVANCE = 'rear_advance'
FINAL_PROBE = 'final_probe'
FINAL_RELEASE = 'final_release'
RETRY_RELEASE = 'retry_release'
CONFIRMED = 'confirmed'
EXIT_RELEASE = 'exit_release'
EXIT_FORWARD = 'exit_forward'
COMPLETE = 'complete'
FAILED = 'failed'

CLAMP_IDLE = 0
CLAMP_PROBING = 1
CLAMP_CONFIRMED = 3
CLAMP_FAILURE_STATES = (4, 5, 6, 7)
CLAMP_NONE = 0
CLAMP_START_PROBE = 1
CLAMP_CANCEL = 2
CLAMP_RELEASE = 3
FRONT_PAIR_MASK = 0x03
ALL_MODULES_MASK = 0x0F


@dataclass
class RuntimeTransitionConfig:
    alignment_samples: int = 10
    lateral_tolerance: float = 0.015
    heading_tolerance: float = 0.035
    front_probe_entry_x: float = 0.20
    align_lateral_gain: float = 1.5
    align_heading_gain: float = 1.8
    max_align_vy: float = 0.05
    max_align_wz: float = 0.15
    approach_speed: float = 0.06
    approach_lateral_gain: float = 1.2
    approach_heading_gain: float = 1.5
    max_approach_vy: float = 0.012
    max_approach_wz: float = 0.05
    rear_advance_speed: float = 0.06
    rear_advance_distance: float = 0.72
    exit_speed: float = 0.06
    exit_distance: float = 0.85
    max_alignment_retries: int = 2


@dataclass
class RuntimeTransitionInput:
    estimate_valid: bool = False
    entry_x: float = 0.0
    lateral_error: float = 0.0
    heading_error: float = 0.0
    traversable: bool = False
    safety_blocked: bool = False
    feedback_valid: bool = True
    clamp_state: int = CLAMP_IDLE
    clamp_mask: int = 0
    contacts: tuple = (False, False, False, False)
    travelled: float = 0.0
    alignment_permitted: bool = True  # 外层可按多帧点云与轴线投影进一步限制


@dataclass
class RuntimeTransitionOutput:
    phase: str
    vx: float = 0.0
    vy: float = 0.0
    wz: float = 0.0
    clamp_action: int = CLAMP_NONE
    module_mask: int = 0
    done: bool = False
    failed: bool = False
    reason: str = ''


def _clamp(value, lower, upper):
    return max(lower, min(upper, value))


class RuntimeRailTransition:
    """按严格顺序推进进轨或离轨，任一夹轨故障都进入失败状态。"""
    def __init__(self, operation, config=None):
        self.config = config or RuntimeTransitionConfig()
        self.operation = operation
        self.phase = ALIGN if operation == 'enter' else EXIT_RELEASE
        self._aligned_count = 0
        self._command_sent = False
        self._phase_travel_origin = 0.0
        self._retry_count = 0

    def _change(self, phase):
        self.phase = phase
        self._command_sent = False

    @staticmethod
    def _confirmed(data, expected_mask):
        return (
            data.clamp_state == CLAMP_CONFIRMED
            and data.clamp_mask == expected_mask
            and all(data.contacts[index] for index in range(4)
                    if expected_mask & (1 << index))
        )

    def update(self, data):
        if self.phase == FAILED:
            return RuntimeTransitionOutput(FAILED, failed=True, reason='transition stopped')
        if self._command_sent and not data.feedback_valid:
            return RuntimeTransitionOutput(self.phase, reason='waiting for current sequence')
        if data.safety_blocked:
            return RuntimeTransitionOutput(self.phase, reason='obstacle hold')
        if self.operation == 'exit':
            if data.clamp_state in CLAMP_FAILURE_STATES:
                self._change(FAILED)
                return RuntimeTransitionOutput(
                    self.phase, failed=True, reason='clamp release failed')
            return self._update_exit(data)
        # 夹轨失败不再永久停在“进轨受阻”。先释放夹轨转向，
        # 再回到 ALIGN 使用新的雷达横向/航向误差重新居中。
        if self.phase != RETRY_RELEASE and data.clamp_state in CLAMP_FAILURE_STATES:
            if (data.clamp_state != 4 or self.phase != FRONT_PROBE
                    or self._retry_count >= self.config.max_alignment_retries):
                self._change(FAILED)
                return RuntimeTransitionOutput(
                    self.phase, failed=True,
                    reason='probe failed or retries exhausted; operator recovery required')
            self._retry_count += 1
            self._change(RETRY_RELEASE)
            self._command_sent = True
            return RuntimeTransitionOutput(
                self.phase, clamp_action=CLAMP_RELEASE,
                module_mask=ALL_MODULES_MASK,
                reason=f'clamp failed; release and radar realign retry '
                       f'{self._retry_count}/{self.config.max_alignment_retries}')
        return self._update_entry(data)

    def _update_entry(self, data):
        if self.phase == RETRY_RELEASE:
            if self._command_sent and data.clamp_state == CLAMP_IDLE:
                self._aligned_count = 0
                self._change(ALIGN)
                return RuntimeTransitionOutput(
                    self.phase, reason='released; radar realignment restarted')
            action = CLAMP_NONE if self._command_sent else CLAMP_RELEASE
            self._command_sent = True
            return RuntimeTransitionOutput(
                self.phase, clamp_action=action,
                module_mask=ALL_MODULES_MASK,
                reason='releasing failed clamp before radar realignment')
        # 对准必须连续多帧满足容差，避免单帧点云抖动触发接近。
        # 可调：alignment_samples、lateral_tolerance、heading_tolerance、
        # align_lateral_gain、align_heading_gain，位置：config/rail_controller.yaml。
        if self.phase in (ALIGN, APPROACH) and not data.estimate_valid:
            return RuntimeTransitionOutput(self.phase, reason='waiting for rail estimate')
        if self.phase in (ALIGN, APPROACH) and not data.traversable:
            return RuntimeTransitionOutput(self.phase, reason='rail entrance is not passable')
        if self.phase == ALIGN:
            aligned = (
                data.alignment_permitted and
                abs(data.lateral_error) <= self.config.lateral_tolerance
                and abs(data.heading_error) <= self.config.heading_tolerance)
            self._aligned_count = self._aligned_count + 1 if aligned else 0
            if self._aligned_count >= self.config.alignment_samples:
                self._change(APPROACH)
            return RuntimeTransitionOutput(
                self.phase,
                # 感知误差表示“轨道相对车体”：轨道在左/逆时针方向时，
                # 按 ROS base_link 坐标约定输出正 vy/正 wz，使误差收敛。
                vy=_clamp(self.config.align_lateral_gain * data.lateral_error,
                          -self.config.max_align_vy, self.config.max_align_vy),
                wz=_clamp(self.config.align_heading_gain * data.heading_error,
                          -self.config.max_align_wz, self.config.max_align_wz))
        if self.phase == APPROACH:
            if data.entry_x <= self.config.front_probe_entry_x and (
                    abs(data.lateral_error) > self.config.lateral_tolerance or
                    abs(data.heading_error) > self.config.heading_tolerance):
                self._aligned_count = 0
                self._change(ALIGN)
                return RuntimeTransitionOutput(ALIGN, reason='alignment drift')
            if data.entry_x <= self.config.front_probe_entry_x:
                self._change(FRONT_PROBE)
                return RuntimeTransitionOutput(self.phase)
            # 尚未接触轨道时继续用较小幅度修正横向和航向误差，
            # 避免“对准后纯直行”在入口接近过程中重新漂到单侧。
            # 前轮开始探测后不再横移，后续仅做纵向上轨。
            return RuntimeTransitionOutput(
                self.phase,
                vx=self.config.approach_speed,
                vy=_clamp(
                    self.config.approach_lateral_gain * data.lateral_error,
                    -self.config.max_approach_vy,
                    self.config.max_approach_vy),
                wz=_clamp(
                    self.config.approach_heading_gain * data.heading_error,
                    -self.config.max_approach_wz,
                    self.config.max_approach_wz))
        if self.phase == FRONT_PROBE:
            # 只探测前两个模块；每个模块转矩接触后应由夹轨闭环停止继续加角。
            if self._command_sent and self._confirmed(data, FRONT_PAIR_MASK):
                self._change(FRONT_RELEASE)
                return RuntimeTransitionOutput(self.phase)
            action = CLAMP_NONE if self._command_sent else CLAMP_START_PROBE
            self._command_sent = True
            return RuntimeTransitionOutput(
                self.phase, clamp_action=action, module_mask=FRONT_PAIR_MASK)
        if self.phase == FRONT_RELEASE:
            if self._command_sent and data.clamp_state == CLAMP_IDLE:
                # 后轮推进距离必须从进入该阶段时开始计算，不能把前面
                # 对准和接近轨道入口的行程计入，否则实车可能刚释放
                # 前轮便直接跳到四轮终验。
                self._phase_travel_origin = data.travelled
                self._change(REAR_ADVANCE)
                return RuntimeTransitionOutput(self.phase)
            action = CLAMP_NONE if self._command_sent else CLAMP_RELEASE
            self._command_sent = True
            return RuntimeTransitionOutput(
                self.phase, clamp_action=action, module_mask=FRONT_PAIR_MASK)
        if self.phase == REAR_ADVANCE:
            # 前轮验证并实测回正后才允许后轮上轨。rear_advance_speed/distance
            # 在轨道控制 YAML 中调节，仿真专用短行程在 rail_controller_sim.yaml。
            phase_travel = max(0.0, data.travelled - self._phase_travel_origin)
            if phase_travel >= self.config.rear_advance_distance:
                self._change(FINAL_PROBE)
                return RuntimeTransitionOutput(self.phase)
            # 前轴已上轨，保持直行，不用横移或转向纠偏。
            return RuntimeTransitionOutput(self.phase, vx=self.config.rear_advance_speed)
        if self.phase == FINAL_PROBE:
            # 四轮终验必须同时具备完整接触位图和夹轨成功状态。
            if self._command_sent and self._confirmed(data, ALL_MODULES_MASK):
                self._change(FINAL_RELEASE)
                return RuntimeTransitionOutput(self.phase)
            action = CLAMP_NONE if self._command_sent else CLAMP_START_PROBE
            self._command_sent = True
            return RuntimeTransitionOutput(
                self.phase, clamp_action=action, module_mask=ALL_MODULES_MASK)
        if self.phase == FINAL_RELEASE:
            if self._command_sent and data.clamp_state == CLAMP_IDLE:
                self._change(CONFIRMED)
                return RuntimeTransitionOutput(self.phase, done=True)
            action = CLAMP_NONE if self._command_sent else CLAMP_RELEASE
            self._command_sent = True
            return RuntimeTransitionOutput(self.phase, clamp_action=action,
                                           module_mask=ALL_MODULES_MASK)
        return RuntimeTransitionOutput(
            self.phase, done=self.phase == CONFIRMED, failed=self.phase == FAILED)

    def _update_exit(self, data):
        if self.phase == EXIT_RELEASE:
            if self._command_sent and data.clamp_state == CLAMP_IDLE:
                self._phase_travel_origin = data.travelled
                self._change(EXIT_FORWARD)
                return RuntimeTransitionOutput(self.phase)
            action = CLAMP_NONE if self._command_sent else CLAMP_RELEASE
            self._command_sent = True
            return RuntimeTransitionOutput(
                self.phase, clamp_action=action, module_mask=ALL_MODULES_MASK)
        if self.phase == EXIT_FORWARD:
            phase_travel = max(0.0, data.travelled - self._phase_travel_origin)
            if phase_travel >= self.config.exit_distance:
                self._change(COMPLETE)
                return RuntimeTransitionOutput(self.phase, done=True)
            return RuntimeTransitionOutput(self.phase, vx=self.config.exit_speed)
        return RuntimeTransitionOutput(
            self.phase, done=self.phase == COMPLETE, failed=self.phase == FAILED)
