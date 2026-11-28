import numpy as np
from types import SimpleNamespace

from sentry_slam.slam_node import (
    SlamNode,
    inverse_transform,
    quaternion_from_matrix,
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
