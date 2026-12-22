"""验证对准、前轮验证、后轮上轨、四轮终验和向前离轨的顺序。"""

from wr_rail_controller.runtime_transition import (
    ALL_MODULES_MASK,
    CLAMP_CONFIRMED,
    CLAMP_IDLE,
    CLAMP_RELEASE,
    CLAMP_START_PROBE,
    FRONT_PAIR_MASK,
    RuntimeRailTransition,
    RuntimeTransitionConfig,
    RuntimeTransitionInput,
)


CLAMP_TIMEOUT = 4


def clear_entry(**values):
    data = RuntimeTransitionInput(
        estimate_valid=True, entry_x=1.0, lateral_error=0.0,
        heading_error=0.0, traversable=True)
    for key, value in values.items():
        setattr(data, key, value)
    return data


def test_runtime_entry_uses_perception_then_two_stage_clamp():
    machine = RuntimeRailTransition(
        'enter', RuntimeTransitionConfig(alignment_samples=1))
    assert machine.update(clear_entry()).phase == 'approach'
    assert machine.update(clear_entry(entry_x=0.5)).vx > 0.0
    assert machine.update(clear_entry(entry_x=0.1)).phase == 'front_probe'
    front = machine.update(clear_entry(entry_x=0.1))
    assert (front.clamp_action, front.module_mask) == (
        CLAMP_START_PROBE, FRONT_PAIR_MASK)
    assert machine.update(clear_entry(
        clamp_state=CLAMP_CONFIRMED, clamp_mask=FRONT_PAIR_MASK,
        contacts=(True, True, False, False))).phase == 'front_release'
    assert machine.update(clear_entry()).clamp_action == CLAMP_RELEASE
    assert machine.update(clear_entry(feedback_valid=False)).phase == 'front_release'
    assert machine.update(clear_entry()).phase == 'rear_advance'
    assert machine.update(clear_entry(travelled=0.5)).vx > 0.0
    assert machine.update(clear_entry(travelled=0.8)).phase == 'final_probe'
    final = machine.update(clear_entry(travelled=0.8))
    assert (final.clamp_action, final.module_mask) == (
        CLAMP_START_PROBE, ALL_MODULES_MASK)
    done = machine.update(clear_entry(
        clamp_state=CLAMP_CONFIRMED, clamp_mask=ALL_MODULES_MASK,
        contacts=(True, True, True, True), travelled=0.8))
    assert not done.done and done.phase == 'final_release'
    release = machine.update(clear_entry())
    assert (release.clamp_action,release.module_mask)==(CLAMP_RELEASE,15)
    assert not machine.update(clear_entry(feedback_valid=False)).done
    assert machine.update(clear_entry()).done


def test_runtime_entry_holds_for_obstacle_or_missing_estimate():
    machine = RuntimeRailTransition('enter')
    assert machine.update(RuntimeTransitionInput()).vx == 0.0
    assert machine.update(clear_entry(safety_blocked=True)).vx == 0.0


def test_clamp_timeout_releases_then_restarts_radar_alignment():
    machine = RuntimeRailTransition(
        'enter', RuntimeTransitionConfig(
            alignment_samples=1, max_alignment_retries=2))
    machine.update(clear_entry())
    machine.update(clear_entry(entry_x=0.1))
    machine.update(clear_entry(entry_x=0.1))

    retry = machine.update(clear_entry(clamp_state=CLAMP_TIMEOUT))
    assert retry.phase == 'retry_release'
    assert retry.clamp_action == CLAMP_RELEASE
    assert retry.module_mask == ALL_MODULES_MASK

    waiting = machine.update(clear_entry(clamp_state=8))
    assert waiting.phase == 'retry_release'
    assert waiting.vx == waiting.vy == waiting.wz == 0.0

    restarted = machine.update(clear_entry(clamp_state=CLAMP_IDLE))
    assert restarted.phase == 'align'
    correction = machine.update(clear_entry(
        lateral_error=0.10, heading_error=-0.10))
    assert correction.vy > 0.0
    assert correction.wz < 0.0


def test_alignment_commands_move_towards_signed_errors():
    machine = RuntimeRailTransition('enter')
    left_ccw = machine.update(clear_entry(
        lateral_error=0.10, heading_error=0.12))
    assert left_ccw.vy > 0.0
    assert left_ccw.wz > 0.0

    machine = RuntimeRailTransition('enter')
    right_cw = machine.update(clear_entry(
        lateral_error=-0.10, heading_error=-0.12))
    assert right_cw.vy < 0.0
    assert right_cw.wz < 0.0


def test_approach_keeps_bounded_alignment_correction():
    machine = RuntimeRailTransition(
        'enter', RuntimeTransitionConfig(alignment_samples=1))
    assert machine.update(clear_entry()).phase == 'approach'
    output = machine.update(clear_entry(
        entry_x=0.5, lateral_error=0.10, heading_error=-0.12))
    assert output.vx > 0.0
    assert 0.0 < output.vy <= machine.config.max_approach_vy
    assert -machine.config.max_approach_wz <= output.wz < 0.0


def test_alignment_closed_loop_reduces_lateral_and_heading_errors():
    config = RuntimeTransitionConfig(alignment_samples=3)
    machine = RuntimeRailTransition('enter', config)
    lateral_error = 0.18
    heading_error = -0.20
    previous_norm = abs(lateral_error) + abs(heading_error)
    for _ in range(120):
        output = machine.update(clear_entry(
            lateral_error=lateral_error, heading_error=heading_error))
        # 相对误差变化：车体向左/逆时针运动时，轨道在车体系中的
        # 横向偏差/航向偏差相应减小。
        lateral_error -= output.vy * 0.05
        heading_error -= output.wz * 0.05
        current_norm = abs(lateral_error) + abs(heading_error)
        assert current_norm <= previous_norm + 1.0e-9
        previous_norm = current_norm
        if machine.phase == 'approach':
            break
    assert machine.phase == 'approach'
    assert abs(lateral_error) <= config.lateral_tolerance
    assert abs(heading_error) <= config.heading_tolerance


def test_runtime_forward_exit_releases_then_drives_configured_distance():
    machine = RuntimeRailTransition('exit')
    release = machine.update(RuntimeTransitionInput())
    assert release.clamp_action == CLAMP_RELEASE
    assert machine.update(RuntimeTransitionInput(clamp_state=CLAMP_IDLE)).phase == 'exit_forward'
    assert machine.update(RuntimeTransitionInput(travelled=0.4)).vx > 0.0
    assert machine.update(RuntimeTransitionInput(travelled=0.9)).done


def test_rear_advance_uses_distance_since_phase_entry():
    machine = RuntimeRailTransition(
        'enter', RuntimeTransitionConfig(
            alignment_samples=1, rear_advance_distance=0.86))
    machine.update(clear_entry())
    machine.update(clear_entry(entry_x=0.1, travelled=1.20))
    machine.update(clear_entry(entry_x=0.1, travelled=1.20))
    machine.update(clear_entry(
        clamp_state=CLAMP_CONFIRMED, clamp_mask=FRONT_PAIR_MASK,
        contacts=(True, True, False, False), travelled=1.20))

    machine.update(clear_entry())
    machine.update(clear_entry(travelled=1.20))
    # 动作开始以来已经走了 1.2 m，但后轮推进阶段才刚开始，
    # 不能因总里程超过 0.86 m 而立即进入四轮终验。
    assert machine.update(clear_entry(travelled=1.20)).vx > 0.0
    assert machine.update(clear_entry(travelled=1.80)).phase == 'rear_advance'
    assert machine.update(clear_entry(travelled=2.07)).phase == 'final_probe'


def test_rear_advance_starts_after_zero_and_drives_straight():
    machine = RuntimeRailTransition(
        'enter', RuntimeTransitionConfig(
            alignment_samples=1, rear_advance_distance=0.86))
    machine.update(clear_entry())
    machine.update(clear_entry(entry_x=0.1))
    machine.update(clear_entry(entry_x=0.1))
    machine.update(clear_entry(
        clamp_state=CLAMP_CONFIRMED, clamp_mask=FRONT_PAIR_MASK,
        contacts=(True, True, False, False)))
    machine.update(clear_entry())
    machine.update(clear_entry())
    output = machine.update(clear_entry(
        lateral_error=0.08, heading_error=0.10, travelled=0.2))
    assert output.phase == 'rear_advance'
    assert output.vx > 0.0
    assert output.vy == 0.0
    assert output.wz == 0.0
    assert output.clamp_action == 0


def test_exit_uses_distance_since_release_completed():
    machine = RuntimeRailTransition(
        'exit', RuntimeTransitionConfig(exit_distance=0.85))
    machine.update(RuntimeTransitionInput(travelled=2.0))
    assert machine.update(RuntimeTransitionInput(
        clamp_state=CLAMP_IDLE, travelled=2.0)).phase == 'exit_forward'
    assert machine.update(RuntimeTransitionInput(travelled=2.0)).vx > 0.0
    assert machine.update(RuntimeTransitionInput(travelled=2.8)).phase == 'exit_forward'
    assert machine.update(RuntimeTransitionInput(travelled=2.86)).done
