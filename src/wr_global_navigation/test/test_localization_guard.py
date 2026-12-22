"""验证预建地图返航前的全局定位可信度门控。"""

import math

from wr_global_navigation.localization_guard import (
    LocalizationGuardConfig,
    evaluate_localization,
)


def covariance(position_variance=0.04, yaw_variance=0.01):
    values = [0.0] * 36
    values[0] = values[7] = position_variance
    values[35] = yaw_variance
    return values


def test_accepts_fresh_map_pose_with_bounded_uncertainty():
    result = evaluate_localization(True, 'map', 0.1, covariance())
    assert result.localized
    assert math.isclose(result.position_stddev, 0.2)


def test_rejects_missing_map_stale_pose_and_wrong_frame():
    assert not evaluate_localization(False, 'map', 0.1, covariance()).localized
    assert not evaluate_localization(True, 'map', 0.8, covariance()).localized
    assert not evaluate_localization(True, 'odom', 0.1, covariance()).localized


def test_rejects_excessive_uncertainty():
    config = LocalizationGuardConfig(max_position_stddev=0.3, max_yaw_stddev=0.2)
    assert not evaluate_localization(
        True, 'map', 0.1, covariance(position_variance=0.16), config).localized
    assert not evaluate_localization(
        True, 'map', 0.1, covariance(yaw_variance=0.09), config).localized


def test_both_horizontal_variances_must_be_valid():
    for axis in (0,7,35):
        for invalid in (-.01,float('nan'),float('inf')):
            values=covariance()
            values[axis]=invalid
            assert not evaluate_localization(True,'map',.1,values).localized


def test_replayed_measurements_cannot_refresh_localization():
    from wr_global_navigation.localization_guard import pose_age_seconds
    for stamp, delay in [(0, .01), (3_000_000_000, .01), (1_000_000_000, .01),
                         (1_900_000_000, .8), (1_900_000_000, float('nan'))]:
        age = pose_age_seconds(2_000_000_000, stamp, delay)
        assert not evaluate_localization(True, 'map', age, covariance()).localized
    assert math.isclose(pose_age_seconds(2_000_000_000, 1_900_000_000, .01), .1)


def test_invalid_pose_geometry():
    from geometry_msgs.msg import Pose
    from wr_global_navigation.localization_guard import valid_pose
    p = Pose()
    p.orientation.w = 1.
    assert valid_pose(p)
    p.orientation.w = 0.
    assert not valid_pose(p)
    p.orientation.w = 1.
    p.position.x = float('nan')
    assert not valid_pose(p)


def test_map_requires_valid_cells_and_metadata():
    from nav_msgs.msg import OccupancyGrid
    from wr_global_navigation.localization_guard import usable_map
    m = OccupancyGrid()
    m.header.frame_id = 'map'
    m.info.width, m.info.height = 2, 1
    m.info.resolution = .1
    m.info.origin.orientation.w = 1.
    for data in ([], [0], [-1, -1], [100, 100]):
        m.data = data
        assert not usable_map(m, 'map')
    m.data = [0, 100]
    assert usable_map(m, 'map')
    m.info.resolution = float('nan')
    assert not usable_map(m, 'map')


def test_jump_is_latched_even_after_a_second_high_confidence_pose():
    from geometry_msgs.msg import Pose
    from wr_global_navigation.localization_guard import PoseContinuity
    p = Pose()
    watch = PoseContinuity()
    assert watch.check(1000000000, p)
    assert not watch.check(1000000000, p)
    p.position.x = .03
    assert watch.check(1100000000, p)
    p.position.x = 4.
    assert not watch.check(1200000000, p)
    assert not watch.check(1300000000, p)
    assert watch.fault


def test_rotated_map_coordinates_and_unknown():
    from geometry_msgs.msg import Pose
    from nav_msgs.msg import OccupancyGrid
    from wr_global_navigation.localization_guard import center_on_free_cell
    m = OccupancyGrid()
    m.info.resolution = .1
    m.info.width, m.info.height = 2, 1
    m.info.origin.orientation.z = m.info.origin.orientation.w = math.sqrt(.5)
    m.data = [0, -1]
    p = Pose()
    p.position.x, p.position.y = -.05, .05
    assert center_on_free_cell(m, p)
    p.position.y = .15
    assert not center_on_free_cell(m, p)
    p.position.y = -.01
    assert not center_on_free_cell(m, p)


def test_correlated_uncertainty_and_unknown_covariance():
    c = covariance(.16)
    c[1] = c[6] = .14
    assert not evaluate_localization(True,'map',0.,c).localized
    c[1] = c[6] = .01
    assert evaluate_localization(True,'map',0.,c).localized
    c[5] = c[30] = .3
    assert not evaluate_localization(True,'map',0.,c).localized
    assert not evaluate_localization(True,'map',0.,[0.]*36).localized
