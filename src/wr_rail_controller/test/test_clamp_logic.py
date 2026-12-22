"""验证单轮转矩接触停止、夹轨超时和过转矩失败处理。"""

import math

import pytest

from wr_rail_controller.clamp_logic import ClampDetector, OvertorqueDetector


def test_requires_sustained_effort_and_low_velocity():
    detector = ClampDetector(confirmation_samples=3)
    angles = [math.radians(4.0)] * 4
    assert detector.update(angles, [0.2] * 4, [3.0] * 4) == [False] * 4
    assert detector.update(angles, [0.0] * 4, [3.0] * 4) == [False] * 4
    assert detector.update(angles, [0.0] * 4, [3.0] * 4) == [False] * 4
    assert detector.update(angles, [0.0] * 4, [3.0] * 4) == [True] * 4


def test_load_stops_scan_before_velocity_is_low_enough_for_confirmation():
    detector = ClampDetector(confirmation_duration=3.0, latch_contacts=False)
    angles = [math.radians(12.0)] * 4
    assert detector.update(angles, [0.17] * 4, [2.0] * 4, dt=0.1) == [False] * 4
    assert detector.loads == [True] * 4
    assert detector.candidates == [False] * 4
    assert detector.hold_times == [0.0] * 4
    assert detector.update(angles, [0.0] * 4, [2.0] * 4, dt=3.0) == [True] * 4


def test_rejects_effort_before_minimum_probe_angle():
    detector = ClampDetector(
        minimum_probe_angle=math.radians(2.0), confirmation_samples=1)
    angles = [math.radians(1.0)] * 4
    assert detector.update(angles, [0.0] * 4, [10.0] * 4) == [False] * 4


def test_tracks_each_module_independently():
    detector = ClampDetector(confirmation_samples=1)
    angles = [math.radians(4.0)] * 4
    assert detector.update(angles, [0.0] * 4, [2.0, 0.0, 2.0, 0.0]) == [True, False, True, False]
    # 模块确认接触后保持停止，即使后续保持转矩降低也不重新加角。
    assert detector.update(angles, [0.0] * 4, [0.0, 0.0, 0.0, 0.0]) == [True, False, True, False]


def test_requires_torque_jump_to_hold_for_three_seconds():
    detector = ClampDetector(
        effort_threshold=1.0,
        effort_jump_threshold=0.5,
        confirmation_duration=3.0,
        confirmation_samples=1)
    detector.update([0.0] * 4, [0.0] * 4, [0.2] * 4, dt=0.1)
    angles = [math.radians(4.0)] * 4
    for _ in range(29):
        assert detector.update(
            angles, [0.0] * 4, [1.2] * 4, dt=0.1) == [False] * 4
    assert detector.update(
        angles, [0.0] * 4, [1.2] * 4, dt=0.1) == [True] * 4


def test_torque_jump_hold_resets_when_contact_is_lost():
    detector = ClampDetector(
        effort_threshold=1.0,
        effort_jump_threshold=0.5,
        confirmation_duration=3.0)
    detector.update([0.0] * 4, [0.0] * 4, [0.0] * 4, dt=1.0)
    angles = [math.radians(4.0)] * 4
    detector.update(angles, [0.0] * 4, [1.2] * 4, dt=2.0)
    detector.update(angles, [0.0] * 4, [0.0] * 4, dt=0.1)
    assert detector.hold_times == [0.0] * 4
    assert detector.update(
        angles, [0.0] * 4, [1.2] * 4, dt=2.0) == [False] * 4


def test_overtorque_is_independent_and_persistent():
    detector = OvertorqueDetector(effort_limit=5.0, confirmation_samples=2)
    assert detector.update([6.0, 0.0, 0.0, 0.0]) == [False] * 4
    assert detector.update([6.0, 0.0, -7.0, 0.0]) == [True, False, False, False]
    assert detector.update([0.0, 0.0, -7.0, 0.0]) == [False, False, True, False]


def test_live_contact_loses_confirmation_when_torque_disappears():
    detector = ClampDetector(confirmation_duration=3.0, latch_contacts=False)
    angles = [math.radians(5.0)] * 4
    assert detector.update(angles, [0.0] * 4, [1.5] * 4, dt=3.0) == [True] * 4
    assert detector.update(angles, [0.0] * 4, [0.0] * 4, dt=0.1) == [False] * 4
    assert detector.hold_times == [0.0] * 4
    assert detector.update(angles, [0.0] * 4, [1.5] * 4, dt=2.9) == [False] * 4


def test_validates_lengths():
    detector = ClampDetector()
    with pytest.raises(ValueError):
        detector.update([0.0], [0.0], [0.0])
    with pytest.raises(ValueError):
        OvertorqueDetector().update([0.0])
