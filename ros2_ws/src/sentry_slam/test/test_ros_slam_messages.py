from pathlib import Path

import numpy as np
import pytest
import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.parameter import Parameter
from sensor_msgs.msg import Imu
from std_srvs.srv import Trigger
from tf2_msgs.msg import TFMessage

from sentry_slam.slam_node import SlamNode, verify_map_manifest


@pytest.fixture
def slam_node(tmp_path):
    rclpy.init()
    node = SlamNode(
        parameter_overrides=[
            Parameter("use_sim_time", value=True),
            Parameter("profile_enabled", value=False),
            Parameter("map_directory", value=str(tmp_path / "map")),
            Parameter(
                "formal_map_directory", value=str(tmp_path / "formal")
            ),
        ]
    )
    try:
        yield node
    finally:
        node.destroy_node()
        rclpy.shutdown()


def _odometry(stamp_s):
    message = Odometry()
    message.header.stamp.sec = int(stamp_s)
    message.header.stamp.nanosec = int((stamp_s % 1.0) * 1e9)
    message.pose.pose.position.x = stamp_s
    message.pose.pose.orientation.w = 1.0
    return message


def _odometry_yaw(stamp_s, yaw):
    message = _odometry(stamp_s)
    message.pose.pose.orientation.z = np.sin(yaw / 2.0)
    message.pose.pose.orientation.w = np.cos(yaw / 2.0)
    return message


def _imu(stamp_s, z_rate):
    message = Imu()
    message.header.stamp.sec = int(stamp_s)
    message.header.stamp.nanosec = int((stamp_s % 1.0) * 1e9)
    message.angular_velocity.z = z_rate
    return message


def test_odom_message_duplicate_and_backward_semantics(slam_node):
    slam_node.on_odom(_odometry(10.0))
    slam_node.on_odom(_odometry(10.1))
    slam_node.on_odom(_odometry(10.1))
    assert slam_node.odom_duplicate_count == 1
    assert len(slam_node.odom_history) == 2
    slam_node.on_odom(_odometry(9.0))
    assert slam_node.odom_backward_count == 1
    assert len(slam_node.odom_history) == 1
    assert slam_node.latest_odom_stamp == 9.0


def test_imu_backward_resets_yaw_history(slam_node):
    slam_node.on_imu(_imu(1.0, 0.5))
    slam_node.on_imu(_imu(1.1, 0.5))
    assert slam_node.imu_relative_yaw < 0.0
    slam_node.on_imu(_imu(0.5, 0.0))
    assert slam_node.imu_backward_count == 1
    assert slam_node.imu_relative_yaw == 0.0
    assert slam_node.imu_yaw == 0.0
    assert len(slam_node.imu_history) == 1


def test_imu_yaw_offset_uses_interpolated_odom_at_imu_stamp(slam_node):
    slam_node.on_odom(_odometry_yaw(1.45, 0.20))
    slam_node.on_odom(_odometry_yaw(1.55, 0.20))
    slam_node.on_odom(_odometry_yaw(10.0, 1.0))
    slam_node.on_imu(_imu(1.5, 0.0))
    assert slam_node.imu_yaw_offset is not None
    assert abs(slam_node.imu_yaw_offset - 0.20) < 1e-9


def test_static_tf_message_resolves_measurement_time_lidar_origin(slam_node):
    transform = TransformStamped()
    transform.header.frame_id = "base_link"
    transform.child_frame_id = "mid360_link"
    transform.transform.translation.x = 0.2
    transform.transform.translation.y = 0.3
    transform.transform.translation.z = 0.4
    transform.transform.rotation.w = 1.0
    slam_node.on_tf_static(TFMessage(transforms=[transform]))
    origin, quality = slam_node.lidar_origin_in_base(10.0)
    np.testing.assert_allclose(origin, [0.2, 0.3, 0.4])
    assert quality == "MEASUREMENT_TIME_TF"


def test_load_service_rejects_invalid_manifest(slam_node):
    directory = slam_node.get_parameter("map_directory").value
    map_directory = Path(directory)
    map_directory.mkdir(parents=True, exist_ok=True)
    (map_directory / "map_manifest.json").write_text("{", encoding="utf-8")
    response = slam_node.load_map(None, Trigger.Response())
    assert not response.success
    assert "INVALID_MANIFEST" in response.message


def test_save_service_refuses_formal_map_target(slam_node):
    formal = slam_node.get_parameter("formal_map_directory").value
    slam_node.set_parameters(
        [Parameter("map_directory", value=formal)]
    )
    response = slam_node.save_map(None, Trigger.Response())
    assert not response.success
    assert "refused formal-map overwrite" in response.message


def test_candidate_map_save_and_load_round_trip(slam_node, tmp_path):
    candidate = tmp_path / "candidate"
    candidate.mkdir()
    (candidate / "superseded-generation.bin").write_bytes(b"stale")
    slam_node.set_parameters(
        [Parameter("map_directory", value=str(candidate))]
    )
    pose = SlamNode.pose_from_xyyaw([1.0, 2.0, 0.2], z=0.3)
    slam_node.pose = pose
    slam_node.keyframes = [
        {
            "stamp_s": 10.0,
            "position": pose[:3, 3].tolist(),
            "yaw_rad": 0.2,
            "pose": pose.tolist(),
            "sensor_origin_base": [0.2, -0.1, 0.3],
            "sensor_origin_quality": "MEASUREMENT_TIME_TF",
        }
    ]
    slam_node.keyframe_scans = [
        np.asarray(
            [[1.0, 0.0, 0.5], [2.0, 0.2, 0.8], [1.5, -0.3, 0.4]]
        )
    ]
    response = slam_node.save_map(None, Trigger.Response())
    assert response.success, response.message
    assert not (candidate / "superseded-generation.bin").exists()
    assert verify_map_manifest(candidate)["status"] == "PASS"

    slam_node.clear_slam_state()
    loaded = slam_node.load_map(None, Trigger.Response())
    assert loaded.success, loaded.message
    assert len(slam_node.keyframes) == 1
    assert len(slam_node.keyframe_scans) == 1
    assert slam_node.occupancy_origin_legacy_keyframes == 0
    (candidate / "global_map.npy").write_bytes(b"corrupt")
    slam_node.clear_slam_state()
    rejected = slam_node.load_map(None, Trigger.Response())
    assert not rejected.success
    assert "hash_mismatches" in rejected.message


def _write_load_candidate(directory, fault=None):
    import hashlib
    import json

    directory.mkdir(parents=True)
    (directory / "keyframes").mkdir()
    np.save(directory / "global_map.npy", np.array([[1., 2., 3.]]))
    (directory / "keyframes/keyframes.json").write_text(json.dumps([{
        "pose": np.eye(4).tolist(), "position": [0., 0., 0.],
        "yaw_rad": 0., "stamp_s": 1., "sensor_origin_base": [0., 0., 0.],
    }]))
    np.savez(directory / "keyframes/keyframe_scans_v2.npz",
             points=np.array([[1., 2., 3.]]), offsets=np.array([0, 1]))
    (directory / "pose_graph.json").write_text('{"edges": [], "optimizations": []}')
    if fault == "missing_keyframes":
        (directory / "keyframes/keyframes.json").unlink()
    elif fault == "bad_shape":
        np.save(directory / "global_map.npy", np.array([1., 2., 3.]))
    elif fault == "bad_scan":
        np.savez(directory / "keyframes/keyframe_scans_v2.npz",
                 points=np.array([[1., 2., 3.]]), offsets=np.array([0, 2]))
    elif fault == "bad_json":
        (directory / "pose_graph.json").write_text('{')
    elif fault == "count_mismatch":
        (directory / "keyframes/keyframes.json").write_text('[]')
    elif fault == "empty_scans":
        np.savez(directory / "keyframes/keyframe_scans_v2.npz",
                 points=np.empty((0, 3)), offsets=np.array([0, 0]))
    elif fault == "edge_out_of_range":
        (directory / "pose_graph.json").write_text(json.dumps({
            "edges": [{"source": 0, "target": 99, "measurement": None,
                       "type": "odometry", "weight": 1.}], "optimizations": [],
        }))
    elif fault == "empty_keyframes":
        (directory / "keyframes/keyframes.json").write_text('[]')
        np.savez(directory / "keyframes/keyframe_scans_v2.npz",
                 points=np.empty((0, 3)), offsets=np.array([0]))
    files = [{"path": str(p.relative_to(directory)), "size_bytes": p.stat().st_size,
              "sha256": hashlib.sha256(p.read_bytes()).hexdigest()}
             for p in directory.rglob('*') if p.is_file()]
    (directory / "map_manifest.json").write_text(json.dumps({
        "schema": "TAIHE-SENTRY-MAP-MANIFEST-002", "complete_file_set": True,
        "files": files,
    }))


@pytest.mark.parametrize('fault', [
    'missing_keyframes', 'bad_shape', 'bad_scan', 'bad_json', 'count_mismatch',
    'rebuild_failure', 'empty_scans', 'empty_keyframes', 'edge_out_of_range',
])
def test_load_rejection_preserves_existing_generation(slam_node, fault, monkeypatch):
    directory = Path(slam_node.get_parameter('map_directory').value)
    _write_load_candidate(directory, fault)
    slam_node.map_points = np.array([[9., 8., 7.]])
    slam_node.keyframes = [{'old_generation': True}]
    slam_node.keyframe_scans = [np.array([[9., 8., 7.]])]
    attributes = ('map_points', 'map_tree', 'pose', 'keyframes', 'keyframe_scans',
                  'pose_graph_edges', 'pose_graph_history', 'occupancy_log_odds',
                  'occupancy_observed', 'occupancy_origin_legacy_keyframes')
    old = {key: getattr(slam_node, key) for key in attributes}
    if fault == 'rebuild_failure':
        def fail_rebuild():
            slam_node.occupancy_observed = np.ones((2, 2), dtype=bool)
            raise ValueError('injected rebuild failure')
        monkeypatch.setattr(slam_node, 'rebuild_map_from_keyframes', fail_rebuild)
    response = slam_node.load_map(None, Trigger.Response())
    assert not response.success
    assert response.message
    for key, value in old.items():
        assert getattr(slam_node, key) is value, key


def test_load_reports_publication_failure_after_commit(slam_node, monkeypatch):
    directory = Path(slam_node.get_parameter('map_directory').value)
    _write_load_candidate(directory)
    slam_node.map_points = np.array([[9., 8., 7.]])
    def fail_publish(*args, **kwargs):
        raise RuntimeError('injected publisher failure')
    monkeypatch.setattr(slam_node, 'publish_occupancy', fail_publish)
    response = slam_node.load_map(None, Trigger.Response())
    assert not response.success
    assert 'map loaded' in response.message
    assert 'publication failed' in response.message
    np.testing.assert_allclose(slam_node.map_points, [[1., 2., 3.]])
