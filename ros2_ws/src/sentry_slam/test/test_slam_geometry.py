import inspect

import numpy as np
from scipy.spatial import cKDTree
from types import SimpleNamespace

from sentry_slam.slam_node import (
    SlamNode,
    assess_registration_quality,
    blend_map_to_odom,
    classify_stamp_sequence,
    inverse_transform,
    interpolate_stamped_transform,
    interpolate_stamped_yaw,
    is_play_epoch_rollback,
    quaternion_from_matrix,
    sensor_origin_in_map,
    transform_matrix,
    voxel_downsample,
)


def test_transform_round_trip():
    matrix = transform_matrix(
        [1.2, -0.3, 0.4],
        [0.0, 0.0, np.sin(0.2), np.cos(0.2)],
    )
    identity = matrix @ inverse_transform(matrix)
    np.testing.assert_allclose(identity, np.eye(4), atol=1.0e-12)


def test_quaternion_round_trip():
    quaternion = np.asarray([0.1, -0.2, 0.3, 0.9])
    quaternion /= np.linalg.norm(quaternion)
    matrix = np.eye(4)
    matrix[:3, :3] = np.array(
        [
            [1 - 2 * (quaternion[1] ** 2 + quaternion[2] ** 2),
             2 * (quaternion[0] * quaternion[1] - quaternion[2] * quaternion[3]),
             2 * (quaternion[0] * quaternion[2] + quaternion[1] * quaternion[3])],
            [2 * (quaternion[0] * quaternion[1] + quaternion[2] * quaternion[3]),
             1 - 2 * (quaternion[0] ** 2 + quaternion[2] ** 2),
             2 * (quaternion[1] * quaternion[2] - quaternion[0] * quaternion[3])],
            [2 * (quaternion[0] * quaternion[2] - quaternion[1] * quaternion[3]),
             2 * (quaternion[1] * quaternion[2] + quaternion[0] * quaternion[3]),
             1 - 2 * (quaternion[0] ** 2 + quaternion[1] ** 2)],
        ]
    )
    result = quaternion_from_matrix(matrix)
    np.testing.assert_allclose(abs(np.dot(result, quaternion)), 1.0, atol=1.0e-12)


def test_voxel_downsample_is_deterministic():
    points = np.asarray(
        [[0.01, 0.01, 0.01], [0.02, 0.02, 0.02], [0.3, 0.3, 0.3]]
    )
    reduced = voxel_downsample(points, 0.1)
    assert reduced.shape == (2, 3)


def test_pose_graph_relative_pose_round_trip():
    parent = SlamNode.pose_from_xyyaw([1.0, 2.0, 0.4], z=0.2)
    child = SlamNode.pose_from_xyyaw([2.0, 2.5, -0.2], z=0.2)
    relative = SlamNode.relative_pose_xyyaw(parent, child)
    reconstructed = parent @ SlamNode.pose_from_xyyaw(relative)
    np.testing.assert_allclose(reconstructed, child, atol=1.0e-12)


def test_bresenham_connects_grid_endpoints():
    cells = SlamNode.bresenham((1, 2), (5, 4))
    assert cells[0] == (1, 2)
    assert cells[-1] == (5, 4)
    assert all(
        abs(x1 - x0) <= 1 and abs(y1 - y0) <= 1
        for (x0, y0), (x1, y1) in zip(cells, cells[1:])
    )


def test_lidar_origin_uses_pose_rotation_not_base_translation_only():
    pose = SlamNode.pose_from_xyyaw([2.0, -1.0, np.pi / 2.0], z=0.3)
    origin = sensor_origin_in_map(pose, [0.4, 0.0, 0.25])
    np.testing.assert_allclose(origin, [2.0, -0.6, 0.55], atol=1e-12)
    assert not np.allclose(origin[:2], pose[:2, 3])


def test_occupancy_integrates_only_the_height_band_segment():
    params = {
        "occupancy_resolution_m": 1.0,
        "occupancy_min_x_m": -2.0,
        "occupancy_max_x_m": 3.0,
        "occupancy_min_y_m": -2.0,
        "occupancy_max_y_m": 3.0,
        "occupancy_min_height_m": 0.12,
        "occupancy_max_height_m": 1.50,
        "occupancy_ray_stride": 1,
        "occupancy_free_log_odds": -0.35,
        "occupancy_occupied_log_odds": 0.75,
        "occupancy_clamp_min": -4.0,
        "occupancy_clamp_max": 4.0,
    }
    node = SlamNode.__new__(SlamNode)
    node.get_parameter = lambda name: SimpleNamespace(value=params[name])
    node.occupancy_log_odds = np.zeros((5, 5), dtype=np.float32)
    node.occupancy_observed = np.zeros((5, 5), dtype=bool)
    points = np.asarray(
        [
            [1.0, 0.0, 0.8],   # wall return inside obstacle band
            [0.0, 1.0, 2.0],   # high return: only slab segment is integrated
            [0.0, -1.0, -0.5], # low return: never marks an obstacle endpoint
        ]
    )
    node.integrate_occupancy(points, np.asarray([0.0, 0.0, 0.6]))
    wall = node.occupancy_log_odds[2, 3]
    assert wall >= params["occupancy_occupied_log_odds"]
    assert node.occupancy_observed[2, 2]
    assert not node.occupancy_observed[4, 4]
    # The floor/ceiling rays contribute free observations. They must not
    # create occupied endpoints outside the configured band.
    assert np.all(
        node.occupancy_log_odds[node.occupancy_observed]
        <= params["occupancy_occupied_log_odds"] + 1e-6
    )


def _occupancy_test_node():
    params = {
        "occupancy_resolution_m": 0.5,
        "occupancy_min_x_m": -3.0,
        "occupancy_max_x_m": 3.0,
        "occupancy_min_y_m": -3.0,
        "occupancy_max_y_m": 3.0,
        "occupancy_min_height_m": 0.12,
        "occupancy_max_height_m": 1.50,
        "occupancy_ray_stride": 1,
        "occupancy_free_log_odds": -0.35,
        "occupancy_occupied_log_odds": 0.75,
        "occupancy_clamp_min": -4.0,
        "occupancy_clamp_max": 4.0,
    }
    node = SlamNode.__new__(SlamNode)
    node.get_parameter = lambda name: SimpleNamespace(value=params[name])
    node.occupancy_log_odds = None
    node.occupancy_observed = None
    node.occupancy_origin_legacy_keyframes = 0
    return node


def test_historical_occupancy_rebuild_matches_same_online_observation():
    pose = SlamNode.pose_from_xyyaw([1.0, 0.5, 0.0])
    origin_base = np.asarray([0.3, 0.0, 0.1])
    scan_base = np.asarray([[1.0, 0.0, 0.4], [2.0, 0.5, 0.8]])
    history = _occupancy_test_node()
    history.keyframes = [
        {
            "pose": pose.tolist(),
            "sensor_origin_base": origin_base.tolist(),
        }
    ]
    history.keyframe_scans = [scan_base]
    history.rebuild_occupancy_from_keyframes()

    online = _occupancy_test_node()
    online.occupancy_arrays()
    online.integrate_occupancy(
        scan_base @ pose[:3, :3].T + pose[:3, 3],
        sensor_origin_in_map(pose, origin_base),
    )
    np.testing.assert_allclose(
        history.occupancy_log_odds, online.occupancy_log_odds
    )
    np.testing.assert_array_equal(
        history.occupancy_observed, online.occupancy_observed
    )


def test_historical_rebuild_refuses_to_guess_missing_sensor_origin():
    pose = SlamNode.pose_from_xyyaw([1.0, 0.5, 0.0])
    history = _occupancy_test_node()
    history.keyframes = [{"pose": pose.tolist()}]
    history.keyframe_scans = [
        np.asarray([[1.0, 0.0, 0.4], [2.0, 0.5, 0.8]])
    ]
    history.rebuild_occupancy_from_keyframes()
    assert history.occupancy_origin_legacy_keyframes == 1
    assert not history.occupancy_observed.any()


def test_timestamped_predictors_interpolate_without_extrapolation():
    first = np.eye(4)
    first[0, 3] = 1.0
    second = np.eye(4)
    second[0, 3] = 2.0
    matrix, quality = interpolate_stamped_transform(
        [(1.0, first), (1.2, second)],
        1.1,
        0.25,
    )
    assert quality == "INTERPOLATED"
    assert abs(matrix[0, 3] - 1.5) < 1e-12
    missing, quality = interpolate_stamped_transform(
        [(1.0, first)], 1.5, 0.15
    )
    assert missing is None
    assert quality is None
    yaw, quality = interpolate_stamped_yaw(
        [(1.0, 3.0), (1.2, -3.0)], 1.1, 0.25
    )
    assert quality == "INTERPOLATED"
    assert abs(abs(yaw) - np.pi) < 0.2
    reordered, quality = interpolate_stamped_transform(
        [(1.2, second), (1.0, first)],
        1.05,
        0.25,
    )
    assert quality == "INTERPOLATED"
    assert abs(reordered[0, 3] - 1.25) < 1e-12


def test_map_to_odom_uses_scan_time_odom_not_latest_callback_odom():
    scan_odom = np.eye(4)
    scan_odom[0, 3] = 1.0
    estimated = np.eye(4)
    estimated[0, 3] = 2.0
    latest_odom = np.eye(4)
    latest_odom[0, 3] = 9.0
    result = blend_map_to_odom(
        current_map_to_odom=np.eye(4),
        estimated_pose=estimated,
        scan_time_odom=scan_odom,
        correction_trust=1.0,
        maximum_translation_m=10.0,
        maximum_rotation_rad=10.0,
    )
    np.testing.assert_allclose(result[:3, 3], [1.0, 0.0, 0.0])
    replay_with_latest = blend_map_to_odom(
        current_map_to_odom=np.eye(4),
        estimated_pose=estimated,
        scan_time_odom=latest_odom,
        correction_trust=1.0,
        maximum_translation_m=10.0,
        maximum_rotation_rad=10.0,
    )
    assert not np.allclose(result, replay_with_latest)
    source = inspect.getsource(SlamNode.on_cloud)
    assert "self.prediction_odom_matrix" in source
    assert "estimated @ inverse_transform(self.latest_odom_matrix)" not in source


def test_timestamp_sequence_classifies_duplicate_backward_and_epoch_reset():
    assert classify_stamp_sequence(None, 1.0) == "FIRST"
    assert classify_stamp_sequence(1.0, 1.1) == "FORWARD"
    assert classify_stamp_sequence(1.0, 1.0) == "DUPLICATE"
    assert classify_stamp_sequence(1.0, 0.9) == "BACKWARD"
    assert not is_play_epoch_rollback(10.0, 9.8, 0.5)
    assert is_play_epoch_rollback(10.0, 1.0, 0.5)


def test_registration_quality_requires_support_and_geometry():
    points = np.asarray(
        [
            [x, y, z]
            for x in (-0.3, 0.0, 0.4)
            for y in (-0.2, 0.1)
            for z in (0.0, 0.25, 0.7)
        ],
        dtype=float,
    )
    accepted = assess_registration_quality(
        points,
        points,
        np.zeros(len(points)),
        0.2,
        minimum_correspondences=10,
        minimum_inlier_ratio=0.8,
        minimum_planar_condition_ratio=1.0e-4,
    )
    assert accepted["status"] == "ACCEPTED"
    assert accepted["inlier_ratio"] == 1.0
    assert accepted["planar_condition_ratio"] > 0.01

    line = np.column_stack((np.linspace(0.0, 1.0, 20), np.zeros(20), np.zeros(20)))
    degenerate = assess_registration_quality(
        line,
        line,
        np.zeros(len(line)),
        0.2,
        minimum_correspondences=10,
        minimum_inlier_ratio=0.8,
        minimum_planar_condition_ratio=1.0e-4,
    )
    assert degenerate["status"] == "REJECTED"
    assert degenerate["planar_condition_ratio"] < 1.0e-10

    plane = np.asarray(
        [[x, y, 0.0] for x in (-0.4, 0.0, 0.5) for y in (-0.3, 0.2, 0.7)],
        dtype=float,
    )
    planar_degenerate = assess_registration_quality(
        plane,
        plane,
        np.zeros(len(plane)),
        0.2,
        minimum_correspondences=6,
        minimum_inlier_ratio=0.8,
        minimum_planar_condition_ratio=1.0e-4,
        minimum_normal_observability_ratio=1.0e-3,
    )
    assert planar_degenerate["status"] == "REJECTED"
    assert planar_degenerate["normal_observability_ratio"] < 1.0e-10


def test_icp_recovers_known_translation_on_asymmetric_cloud():
    source = np.asarray(
        [
            [x, y, z]
            for x in (-0.35, 0.0, 0.4)
            for y in (-0.25, 0.15)
            for z in (0.0, 0.3, 0.8)
        ],
        dtype=float,
    )
    expected = np.array([0.12, -0.08, 0.03])
    target = source + expected
    node = SlamNode.__new__(SlamNode)
    params = {
        "icp_max_correspondence_m": 0.8,
        "icp_iterations": 30,
        "icp_min_points": 10,
    }
    node.get_parameter = lambda name: SimpleNamespace(value=params[name])
    node.map_points = target
    node.map_tree = cKDTree(target)
    initial = np.eye(4)
    estimated, rmse, correspondences, history = node.icp(source, initial)
    np.testing.assert_allclose(estimated[:3, 3], expected, atol=1.0e-6)
    assert rmse is not None and rmse < 1.0e-6
    assert correspondences >= 10
    assert history
