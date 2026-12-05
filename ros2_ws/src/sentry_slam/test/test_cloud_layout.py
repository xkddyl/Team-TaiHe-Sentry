"""Exercise production callbacks with real messages and transport-only doubles."""
from collections import defaultdict, deque
import json
from types import SimpleNamespace

import numpy as np
import pytest
from builtin_interfaces.msg import Time
from geometry_msgs.msg import TransformStamped
from sensor_msgs.msg import PointCloud2, PointField

from sentry_slam.preprocess import PreprocessNode, make_cloud
from sentry_slam.slam_node import SlamNode
from sentry_fusion.fusion_node import SentryFusionNode


def cloud_message(big=False, padding=0):
    values = np.array([[1., 0., .5], [2., 0., .5]], dtype='>f4' if big else '<f4')
    cloud = make_cloud('mid360_link', Time(sec=10), values)
    cloud.height, cloud.width = 2, 1
    cloud.row_step = 12 + padding
    cloud.is_bigendian = big
    cloud.data = b''.join(row.tobytes() + b'\x00' * padding for row in values)
    return cloud


def fake_node():
    published, statuses = [], []
    transform = TransformStamped()
    transform.transform.rotation.w = 1.
    params = dict(base_frame='base_link', minimum_range_m=.1, maximum_range_m=30.,
                  maximum_cloud_age_s=.5, ground_filter_enabled=False,
                  ground_y_threshold_m=.08, self_filter_max_radius_m=0.,
                  self_filter_y_min_m=-.8, self_filter_y_max_m=.8, voxel_size_m=.01)
    node = SimpleNamespace(
        get_parameter=lambda name: SimpleNamespace(value=params[name]),
        simulation_time_s=10., buffer=SimpleNamespace(lookup_transform=lambda *a, **k: transform),
        publisher=SimpleNamespace(publish=published.append),
        status_publisher=SimpleNamespace(publish=lambda msg: statuses.append(json.loads(msg.data))),
        frames=0, rejected_tf=0, rejected_stale=0, last_status=None,
        stats=defaultdict(int), clouds=deque(maxlen=3),
        publish_status=statuses.append, try_process_queued_cloud=lambda: None,
        _last_cloud_callback_wall=None, last_cloud_stamp=9., latest_odom_matrix=np.eye(4),
    )
    return node, published, statuses


@pytest.mark.parametrize('big,padding', [(False, 8), (True, 0), (True, 8)])
def test_preprocess_preserves_padded_cloud_coordinates_and_input(big, padding):
    cloud = cloud_message(big, padding)
    before = bytes(cloud.data)
    node, output, _ = fake_node()
    PreprocessNode.on_cloud(node, cloud)
    assert len(output) == 1
    points = np.frombuffer(bytes(output[0].data), dtype='<f4').reshape(-1, 3)
    np.testing.assert_allclose(points, [[1., 0., .5], [2., 0., .5]])
    assert bytes(cloud.data) == before
    assert output[0].header.stamp == cloud.header.stamp == Time(sec=10)


@pytest.mark.parametrize('callback', [PreprocessNode.on_cloud, SlamNode.on_cloud, SentryFusionNode.on_cloud])
@pytest.mark.parametrize('fault', ['missing_z', 'short_buffer', 'bad_row_step', 'vector_x'])
def test_cloud_callbacks_diagnose_malformed_layout(callback, fault):
    cloud = cloud_message()
    if fault == 'missing_z':
        cloud.fields = cloud.fields[:2]
    elif fault == 'short_buffer':
        cloud.data = cloud.data[:-1]
    elif fault == 'bad_row_step':
        cloud.row_step = 4
    elif fault == 'vector_x':
        cloud.fields[0].count = 2
    node, output, statuses = fake_node()
    callback(node, cloud)
    assert not output and not node.clouds
    assert statuses[-1].get('status', statuses[-1].get('state')) == 'INVALID_CLOUD_DROPPED'
    assert statuses[-1]['error']


def test_slam_rejects_nonfinite_points_even_when_dense():
    cloud = make_cloud('base_link', Time(sec=10), np.full((25, 3), np.nan))
    cloud.is_dense = True
    node, _, statuses = fake_node()
    SlamNode.on_cloud(node, cloud)
    assert statuses[-1]['status'] == 'NONFINITE_CLOUD_POINTS_DROPPED'
    assert statuses[-1]['invalid_points'] == 25


def test_xyz_reader_handles_mixed_precision_and_unrelated_fields():
    import struct
    from sentry_slam.preprocess import read_xyz_points

    cloud = PointCloud2(height=1, width=1, point_step=24, row_step=24,
                        is_bigendian=True, data=struct.pack('>IffdI', 7, 1., 2., 3., 99))
    cloud.fields = [
        PointField(name='id', offset=0, datatype=PointField.UINT32, count=1),
        PointField(name='x', offset=4, datatype=PointField.FLOAT32, count=1),
        PointField(name='y', offset=8, datatype=PointField.FLOAT32, count=1),
        PointField(name='z', offset=12, datatype=PointField.FLOAT64, count=1),
    ]
    before = bytes(cloud.data)
    np.testing.assert_array_equal(read_xyz_points(cloud), [[1., 2., 3.]])
    assert bytes(cloud.data) == before


def test_preprocess_filters_dense_nonfinite_points_with_counts():
    cloud = make_cloud('mid360_link', Time(sec=10),
                       np.array([[1., 0., .5], [np.nan, 0., .5], [np.inf, 0., .5]]))
    cloud.is_dense = True
    node, output, statuses = fake_node()
    PreprocessNode.on_cloud(node, cloud)
    assert output[0].width == 1
    assert statuses[-1]['raw_count'] == 3
    assert statuses[-1]['finite_count'] == 1
