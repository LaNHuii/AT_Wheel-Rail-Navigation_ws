"""验证双平行轨道检测、入口位姿、尺寸约束与通行性判断。"""

import math

import numpy as np

from wr_rail_perception.rail_geometry import detect_rail_geometry


def scene(two_rails=True, centre_y=0.0, heading=0.0):
    rng = np.random.default_rng(4)
    ground_x = rng.uniform(0.15, 4.0, 3500)
    ground_y = rng.uniform(-1.2, 1.2, 3500)
    ground_z = rng.normal(-0.253, 0.002, 3500)
    points = [np.column_stack((ground_x, ground_y, ground_z))]
    direction = np.array([math.cos(heading), math.sin(heading)])
    normal = np.array([-direction[1], direction[0]])
    for offset in (-0.30, 0.30) if two_rails else (-0.30,):
        along = np.linspace(0.35, 3.6, 180)
        xy = along[:, None] * direction + (centre_y + offset) * normal
        xy += rng.normal(0.0, 0.004, xy.shape)
        z = rng.normal(-0.203, 0.003, along.shape[0])
        points.append(np.column_stack((xy, z)))
    return np.vstack(points)


def test_detects_parallel_rails_with_expected_spacing():
    result = detect_rail_geometry(scene())
    assert result.detected
    assert abs(result.spacing - 0.60) < 0.03
    assert abs(result.entry_y) < 0.03
    assert abs(result.heading) < math.radians(2.0)
    assert result.visible_length > 2.5
    assert result.confidence > 0.75
    assert not result.blocked


def test_estimates_offset_and_heading():
    result = detect_rail_geometry(scene(centre_y=0.12, heading=math.radians(4.0)))
    assert result.detected
    assert abs(result.entry_y - 0.12) < 0.06
    assert abs(result.lateral_error - 0.12) < 0.03
    assert abs(result.heading - math.radians(4.0)) < math.radians(2.0)


def test_lateral_error_is_signed_perpendicular_distance():
    left = detect_rail_geometry(scene(centre_y=0.15, heading=math.radians(12.0)))
    right = detect_rail_geometry(scene(centre_y=-0.15, heading=math.radians(-12.0)))
    assert left.detected and right.detected
    assert 0.11 < left.lateral_error < 0.19
    assert -0.19 < right.lateral_error < -0.11


def test_rejects_single_line():
    result = detect_rail_geometry(scene(two_rails=False))
    assert not result.detected


def test_marks_tall_objects_inside_track_as_blocked():
    points = scene()
    obstacle = np.column_stack((
        np.full(20, 1.5), np.linspace(-0.1, 0.1, 20), np.full(20, 0.1)))
    result = detect_rail_geometry(np.vstack((points, obstacle)))
    assert result.detected and result.blocked


def test_multiple_entrances_need_unique_lateral_prior():
    from wr_rail_perception.rail_geometry import RailGeometryConfig
    points = np.vstack([scene(centre_y=-.5), scene(centre_y=.5)[3500:]])
    assert 'ambiguous' in detect_rail_geometry(points).reason
    cfg = RailGeometryConfig(use_entry_prior=1, expected_lateral=.50)
    result = detect_rail_geometry(points, cfg)
    assert result.detected and abs(result.lateral_error-.5)<.02
    cfg.expected_lateral = .0
    assert not detect_rail_geometry(points, cfg).detected


def test_disjoint_parallel_sections_are_not_an_entrance():
    points = scene()
    assert not detect_rail_geometry(np.vstack([points[:3575],points[-75:]])).detected


def test_confirm_resets_after_blockage_replay_and_jump():
    from wr_rail_perception.rail_geometry import EntranceConfirmation
    gate=EntranceConfirmation()
    r=detect_rail_geometry(scene())
    assert [gate.accept(r,i) for i in [1,2,2,3,4,5]]==[False,False,False,False,False,True]
    r.blocked=True
    assert not gate.accept(r,6)
    r.blocked=False
    assert not gate.accept(r,7)
    assert not gate.accept(r,8)
    r.lateral_error+=.4
    assert not gate.accept(r,9)
    assert not gate.accept(r,10)
    assert not gate.accept(r,400000010)


def test_motion_window_static_object_and_odom_jump():
    from wr_rail_perception.rail_geometry import MotionWindow
    window=MotionWindow()
    for i in range(3):
        points=window.push(1+i*100000000,np.array([[1.-.03*i,0.,0.]]),
                           np.eye(3),np.array([.03*i,0.,0.]))
    assert np.allclose(points,[[.94,0.,0.]]*3)
    assert window.push(300000001,points,np.eye(3),np.ones(3)) is None


def test_fusion_does_not_override_veto():
    from wr_rail_perception.rail_geometry import combine_results,RailGeometryResult
    clear=detect_rail_geometry(scene())
    blocked=RailGeometryResult(True,blocked=True)
    assert combine_results(clear,blocked).blocked
    assert combine_results(blocked,clear).blocked
    assert not combine_results(clear,detect_rail_geometry(scene(centre_y=.25))).detected
    assert combine_results(RailGeometryResult(False,reason='insufficient rail-height points'),clear).detected
