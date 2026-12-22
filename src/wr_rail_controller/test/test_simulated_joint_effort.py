"""检查实际施力仿真不会伪造转矩、转速或过期接触证据。"""
from types import SimpleNamespace

import pytest
from rclpy.time import Time

from wr_rail_controller.rail_controller_node import RailControllerNode
from wr_interfaces.msg import RailClampCommand


def inputs(support, age=0.0):
    now = Time(nanoseconds=2_000_000_000)
    node = SimpleNamespace(
        simulate_contact=True, use_simulated_joint_effort=True,
        positions=[0.1] * 4, velocities=[0.17, 0.0, -0.15, 0.0],
        efforts=[0.13, -2.3, 0.27, 1.4],
        simulated_geometric_efforts=support,
        geometric_feedback_at=Time(nanoseconds=int((2.0 - age) * 1e9)),
        feedback_timeout=0.2,
        get_clock=lambda: SimpleNamespace(now=lambda: now))
    return node, RailControllerNode.simulated_detector_inputs(node)


def test_contact_never_replaces_actual_effort_or_velocity():
    node, (velocity, effort) = inputs([1.0] * 4)
    assert velocity == node.velocities
    assert effort == node.efforts
    assert 1.2 not in effort


@pytest.mark.parametrize('age', [0.0, 0.1])
def test_no_rail_contact_cannot_confirm_motor_load(age):
    _, (_, effort) = inputs([0.0, 1.0, 0.0, 1.0], age)
    assert effort == [0.0, -2.3, 0.0, 1.4]


def test_stale_collision_feedback_cannot_confirm_clamp():
    _, (_, effort) = inputs([1.0] * 4, age=0.3)
    assert effort == [0.0] * 4


def clamp_node():
    commands = []
    node = SimpleNamespace(
        get_clock=lambda: SimpleNamespace(now=lambda: Time(nanoseconds=2_000_000_000)),
        next_sequence=lambda _sequence: None,
        sequence_id=12, feedback_state=0,
        positions=[-0.19, 0.24, 0.0, 0.0], velocities=[0.0] * 4,
        detector=SimpleNamespace(reset=lambda: None),
        overtorque_detector=SimpleNamespace(reset=lambda: None),
        feedback_is_fresh=lambda _index: True,
        selected_indices=RailControllerNode.selected_indices,
        publish_semantic_command=lambda action, mask: commands.append((action, mask)),
        active_mode=1)
    return node, commands


def test_final_probe_clears_evidence_and_commands_all():
    node, commands = clamp_node()
    RailControllerNode.start_clamp(node, RailClampCommand.ALL_MODULES)
    assert not any(node.contact_flags)
    assert node.hold_angles == node.positions
    assert node.active_module_mask == RailClampCommand.ALL_MODULES
    assert commands == [(RailClampCommand.START_PROBE, 0x0f)]


def test_failed_attempt_release_clears_previous_front_verification():
    node, _commands = clamp_node()
    RailControllerNode.start_release(node, RailClampCommand.ALL_MODULES)
    assert not node.pending_on_rail
