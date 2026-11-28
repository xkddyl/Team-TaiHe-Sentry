import numpy as np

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
