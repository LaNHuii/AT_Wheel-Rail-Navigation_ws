"""四个舍轮模块的夹轨探测与转矩接触判断逻辑。

本模块为上位机参考闭环；硬过流、堵转保护和单轮接触即停必须在 STM32 实时实现。
探测角度、速度、转矩阈值与超时待实车标定，配置位置为 config/rail_controller.yaml。
"""

import math


class ClampDetector:
    """根据空载转矩跳变和持续时间独立确认每个夹轨模块。"""

    def __init__(
        self,
        module_count=4,
        effort_threshold=1.0,
        velocity_threshold=0.03,
        minimum_probe_angle=math.radians(0.5),
        confirmation_samples=5,
        effort_jump_threshold=0.2,
        confirmation_duration=0.0,
        latch_contacts=True,
    ):
        if module_count <= 0 or confirmation_samples <= 0:
            raise ValueError('module_count and confirmation_samples must be positive')
        if (
                effort_threshold <= 0.0 or effort_jump_threshold < 0.0
                or velocity_threshold < 0.0 or minimum_probe_angle < 0.0
                or confirmation_duration < 0.0):
            raise ValueError('clamp thresholds are invalid')
        self.module_count = module_count
        self.effort_threshold = effort_threshold
        self.velocity_threshold = velocity_threshold
        self.minimum_probe_angle = minimum_probe_angle
        self.confirmation_samples = confirmation_samples
        self.effort_jump_threshold = effort_jump_threshold
        self.confirmation_duration = confirmation_duration
        self.latch_contacts = bool(latch_contacts)
        self.reset()

    def reset(self):
        self._counts = [0] * self.module_count
        self._hold_times = [0.0] * self.module_count
        self._effort_baselines = [0.0] * self.module_count
        self._effort_jumps = [0.0] * self.module_count
        self._candidates = [False] * self.module_count
        self._loads = [False] * self.module_count
        self._contacted = [False] * self.module_count

    @property
    def hold_times(self):
        return list(self._hold_times)

    @property
    def effort_jumps(self):
        return list(self._effort_jumps)

    @property
    def candidates(self):
        return list(self._candidates)

    @property
    def loads(self):
        """转矩负载出现即停止加角；尚未满足低转速和持续时间确认。"""
        return list(self._loads)

    def update(self, angles, velocities, efforts, dt=None):
        if not (len(angles) == len(velocities) == len(efforts) == self.module_count):
            raise ValueError('angles, velocities, and efforts must match module_count')
        for index, (angle, velocity, effort) in enumerate(zip(angles, velocities, efforts)):
            if self._contacted[index] and self.latch_contacts:
                self._candidates[index] = True
                self._loads[index] = True
                continue
            magnitude = abs(effort)
            # 夹轨动作前持续更新空载基线，避免电机零偏被当成接触。
            if abs(angle) < self.minimum_probe_angle:
                self._effort_baselines[index] = magnitude
            jump = max(0.0, magnitude - self._effort_baselines[index])
            self._effort_jumps[index] = jump
            load = (
                abs(angle) >= self.minimum_probe_angle
                and magnitude >= self.effort_threshold
                and jump >= self.effort_jump_threshold
            )
            self._loads[index] = load
            candidate = load and abs(velocity) <= self.velocity_threshold
            self._candidates[index] = candidate
            self._counts[index] = self._counts[index] + 1 if candidate else 0
            self._hold_times[index] = (
                self._hold_times[index] + max(0.0, float(dt))
                if candidate and dt is not None else
                (self._hold_times[index] if candidate else 0.0))
            confirmed = (
                self._hold_times[index] >= self.confirmation_duration
                if self.confirmation_duration > 0.0 and dt is not None
                else self._counts[index] >= self.confirmation_samples)
            if confirmed:
                self._contacted[index] = True
            elif not self.latch_contacts:
                self._contacted[index] = False
        return list(self._contacted)


class OvertorqueDetector:
    """Short persistence filter for the independent hard-fault threshold."""

    def __init__(self, module_count=4, effort_limit=3.0, confirmation_samples=2):
        if module_count <= 0 or confirmation_samples <= 0 or effort_limit <= 0.0:
            raise ValueError('overtorque detector parameters must be positive')
        self.module_count = module_count
        self.effort_limit = effort_limit
        self.confirmation_samples = confirmation_samples
        self.reset()

    def reset(self):
        self._counts = [0] * self.module_count

    def update(self, efforts):
        if len(efforts) != self.module_count:
            raise ValueError('efforts must match module_count')
        faults = []
        for index, effort in enumerate(efforts):
            excessive = abs(effort) >= self.effort_limit
            self._counts[index] = self._counts[index] + 1 if excessive else 0
            faults.append(self._counts[index] >= self.confirmation_samples)
        return faults


class SimulatedProbeFilter:
    """只用于 Gazebo 关节反馈。按实测角度包络估算停稳，不用指令值替代反馈。"""

    def __init__(self, window=.30, tau=.25, max_gap=.08):
        from collections import deque
        self.history = deque()
        self.window = window
        self.tau = tau
        self.max_gap = max_gap
        self.effort = [0.] * 4
        self.last = None

    def update(self, stamp, angles, torques, contacts):
        if not all(len(v) == 4 for v in (angles, torques, contacts)):
            raise ValueError('expected four modules')
        if (not math.isfinite(stamp) or not all(map(math.isfinite, angles))
                or not all(map(math.isfinite, torques))):
            self.history.clear()
            self.last = None
            self.effort = [0.] * 4
            return [math.inf] * 4, list(self.effort), 0.
        dt = stamp - self.last if self.last is not None else 0.
        if dt < 0. or dt > self.max_gap:
            self.history.clear()
            self.effort = [0.] * 4
            dt = 0.
        if dt > 0. or not self.history:
            self.history.append((stamp, tuple(angles)))
        self.last = stamp
        while len(self.history) > 1 and self.history[1][0] <= stamp - self.window:
            self.history.popleft()
        span = stamp - self.history[0][0]
        speeds = [math.inf] * 4
        alpha = dt / (self.tau + dt) if dt > 0. else 0.
        for i in range(4):
            if contacts[i] and contacts[i] > 0.:
                self.effort[i] += alpha * (abs(torques[i]) - self.effort[i])
            else:
                self.effort[i] = 0.
            if span + 1e-9 >= self.window and len(self.history) >= 5:
                # 使用峰峰值，避免往复运动被首末角相同掩盖。
                samples = [row[i] for _, row in self.history]
                speeds[i] = (max(samples) - min(samples)) / span
        return speeds, list(self.effort), dt
