"""Frame-level LiDAR odometry fused with IMU/wheel predictions.

This is intentionally named a frame-level scan-to-map baseline. The RTX
LiDAR surrogate has no trustworthy per-point timestamps, so this node does
not claim point-wise deskew or a tightly coupled Point-LIO implementation.
"""

from __future__ import annotations

import csv
import ctypes
import errno
import hashlib
import json
import math
import os
import shutil
import time
from collections import deque
from datetime import datetime, timezone
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import Point, TransformStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path as NavPath
from visualization_msgs.msg import Marker, MarkerArray
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import (
    QoSDurabilityPolicy,
    QoSHistoryPolicy,
    QoSProfile,
    QoSReliabilityPolicy,
)
from rclpy.time import Time
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation, Slerp
from scipy.optimize import least_squares
from sensor_msgs.msg import PointCloud2, PointField
from sentry_slam.preprocess import read_xyz_points
from sensor_msgs.msg import Imu
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformBroadcaster, TransformException
from tf2_msgs.msg import TFMessage


PROJECT_ROOT = Path(
    os.environ.get("SENTRY_PROJECT_ROOT", Path(__file__).resolve().parents[3])
).resolve()


def stamp_seconds(stamp):
    return float(stamp.sec) + float(stamp.nanosec) * 1.0e-9


def transform_matrix(position, quaternion):
    x, y, z, w = (float(value) for value in quaternion)
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    x, y, z, w = x / norm, y / norm, z / norm, w / norm
    rotation = np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ]
    )
    matrix = np.eye(4)
    matrix[:3, :3] = rotation
    matrix[:3, 3] = np.asarray(position, dtype=float)
    return matrix


def inverse_transform(matrix):
    result = np.eye(4)
    result[:3, :3] = matrix[:3, :3].T
    result[:3, 3] = -result[:3, :3] @ matrix[:3, 3]
    return result


def quaternion_from_matrix(matrix):
    q = np.empty(4)
    trace = np.trace(matrix[:3, :3])
    if trace > 0:
        s = math.sqrt(trace + 1.0) * 2.0
        q[3] = 0.25 * s
        q[0] = (matrix[2, 1] - matrix[1, 2]) / s
        q[1] = (matrix[0, 2] - matrix[2, 0]) / s
        q[2] = (matrix[1, 0] - matrix[0, 1]) / s
    else:
        index = int(np.argmax(np.diag(matrix[:3, :3])))
        if index == 0:
            s = math.sqrt(
                1.0 + matrix[0, 0] - matrix[1, 1] - matrix[2, 2]
            ) * 2.0
            q[3] = (matrix[2, 1] - matrix[1, 2]) / s
            q[0] = 0.25 * s
            q[1] = (matrix[0, 1] + matrix[1, 0]) / s
            q[2] = (matrix[0, 2] + matrix[2, 0]) / s
        elif index == 1:
            s = math.sqrt(
                1.0 + matrix[1, 1] - matrix[0, 0] - matrix[2, 2]
            ) * 2.0
            q[3] = (matrix[0, 2] - matrix[2, 0]) / s
            q[0] = (matrix[0, 1] + matrix[1, 0]) / s
            q[1] = 0.25 * s
            q[2] = (matrix[1, 2] + matrix[2, 1]) / s
        else:
            s = math.sqrt(
                1.0 + matrix[2, 2] - matrix[0, 0] - matrix[1, 1]
            ) * 2.0
            q[3] = (matrix[1, 0] - matrix[0, 1]) / s
            q[0] = (matrix[0, 2] + matrix[2, 0]) / s
            q[1] = (matrix[1, 2] + matrix[2, 1]) / s
            q[2] = 0.25 * s
    return q / np.linalg.norm(q)


def voxel_downsample(points, voxel_size):
    if len(points) == 0:
        return points
    keys = np.floor(points / voxel_size).astype(np.int64)
    _, indices = np.unique(keys, axis=0, return_index=True)
    return points[indices]


def make_cloud(frame_id, stamp, points):
    cloud = PointCloud2()
    cloud.header.frame_id = frame_id
    cloud.header.stamp = stamp
    cloud.height = 1
    cloud.width = int(len(points))
    cloud.fields = [
        PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
        PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
        PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
    ]
    cloud.is_bigendian = False
    cloud.point_step = 12
    cloud.row_step = cloud.point_step * cloud.width
    cloud.data = np.asarray(points, dtype="<f4").tobytes()
    cloud.is_dense = False
    return cloud


def sha256_file(path):
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def verify_map_manifest(directory):
    manifest_path = directory / "map_manifest.json"
    if not manifest_path.is_file():
        return {
            "status": "LEGACY_WITHOUT_MANIFEST",
            "missing": [],
            "hash_mismatches": [],
            "size_mismatches": [],
            "unexpected": [],
        }
    try:
        manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    except (OSError, ValueError, TypeError) as exc:
        return {
            "status": "INVALID_MANIFEST",
            "error": str(exc),
            "missing": [],
            "hash_mismatches": [],
            "unexpected": [],
            "size_mismatches": [],
        }
    supported_schemas = {
        "TAIHE-SENTRY-MAP-MANIFEST-001",
        "TAIHE-SENTRY-MAP-MANIFEST-002",
    }
    if (
        not isinstance(manifest, dict)
        or not isinstance(manifest.get("schema"), str)
        or manifest.get("schema") not in supported_schemas
        or not isinstance(manifest.get("files"), list)
        or not manifest.get("files")
        or (
            manifest.get("schema") == "TAIHE-SENTRY-MAP-MANIFEST-002"
            and manifest.get("complete_file_set") is not True
        )
    ):
        return {
            "status": "INVALID_MANIFEST",
            "error": "unsupported or malformed manifest schema",
            "missing": [],
            "hash_mismatches": [],
            "unexpected": [],
            "size_mismatches": [],
        }
    listed_rows = [
        str(row.get("path", ""))
        for row in manifest.get("files", [])
        if isinstance(row, dict) and row.get("path")
    ]
    if len(listed_rows) != len(set(listed_rows)):
        return {
            "status": "INVALID_MANIFEST",
            "error": "duplicate map manifest paths",
            "missing": [],
            "hash_mismatches": [],
            "unexpected": [],
            "size_mismatches": [],
        }
    listed = set(listed_rows)
    missing = []
    mismatches = []
    size_mismatches = []
    directory_resolved = directory.resolve()
    for row in manifest.get("files", []):
        if not isinstance(row, dict):
            return {
                "status": "INVALID_MANIFEST",
                "error": "manifest file entries must be objects",
                "missing": [],
                "hash_mismatches": [],
                "unexpected": [],
                "size_mismatches": [],
            }
        relative = str(row.get("path", ""))
        expected_hash = str(row.get("sha256", ""))
        expected_size = row.get("size_bytes")
        candidate = (directory / relative).resolve()
        try:
            candidate.relative_to(directory_resolved)
        except ValueError:
            return {
                "status": "INVALID_MANIFEST",
                "error": f"manifest path escapes map directory: {relative}",
                "missing": [],
                "hash_mismatches": [],
                "unexpected": [],
                "size_mismatches": [],
            }
        if (
            not relative
            or len(expected_hash) != 64
            or any(character not in "0123456789abcdef" for character in expected_hash)
            or not isinstance(expected_size, int)
            or isinstance(expected_size, bool)
            or expected_size < 0
        ):
            return {
                "status": "INVALID_MANIFEST",
                "error": f"invalid manifest row: {relative}",
                "missing": [],
                "hash_mismatches": [],
                "unexpected": [],
                "size_mismatches": [],
            }
        path = directory / relative
        if not path.is_file():
            missing.append(relative)
            continue
        if path.stat().st_size != expected_size:
            size_mismatches.append(relative)
        if sha256_file(path) != expected_hash:
            mismatches.append(relative)
    unexpected = sorted(
        str(path.relative_to(directory))
        for path in directory.rglob("*")
        if path.is_file()
        and path != manifest_path
        and str(path.relative_to(directory)) not in listed
    )
    return {
        "status": (
            "PASS"
            if (
                not missing
                and not mismatches
                and not unexpected
                and not size_mismatches
            )
            else "FAIL"
        ),
        "missing": missing,
        "hash_mismatches": mismatches,
        "size_mismatches": size_mismatches,
        "unexpected": unexpected,
        "manifest": manifest,
    }


def interpolate_stamped_transform(history, stamp, maximum_gap_s):
    """Interpolate a timestamped SE(3) history without extrapolation."""
    if not history:
        return None, None
    rows = sorted(
        (
            (float(value), np.asarray(matrix, dtype=np.float64))
            for value, matrix in history
        ),
        key=lambda item: item[0],
    )
    for value, matrix in rows:
        if abs(value - stamp) <= 1.0e-9:
            return matrix.copy(), "EXACT"
    before = None
    after = None
    for value, matrix in rows:
        if value <= stamp:
            before = (value, matrix)
        elif after is None:
            after = (value, matrix)
            break
    if before is not None and after is not None:
        gap = after[0] - before[0]
        if gap <= maximum_gap_s and gap > 1.0e-9:
            alpha = (stamp - before[0]) / gap
            rotations = Rotation.from_matrix(
                [before[1][:3, :3], after[1][:3, :3]]
            )
            slerp = Slerp([0.0, 1.0], rotations)(alpha)
            result = np.eye(4)
            result[:3, :3] = slerp.as_matrix()
            result[:3, 3] = (
                (1.0 - alpha) * before[1][:3, 3]
                + alpha * after[1][:3, 3]
            )
            return result, "INTERPOLATED"
    nearest = min(rows, key=lambda item: abs(item[0] - stamp))
    if abs(nearest[0] - stamp) <= maximum_gap_s:
        return nearest[1].copy(), "NEAREST"
    return None, None


def interpolate_stamped_yaw(history, stamp, maximum_gap_s):
    if not history:
        return None, None
    rows = sorted(
        ((float(value), float(yaw)) for value, yaw in history),
        key=lambda item: item[0],
    )
    for value, yaw in rows:
        if abs(value - stamp) <= 1.0e-9:
            return float(yaw), "EXACT"
    before = after = None
    for value, yaw in rows:
        if value <= stamp:
            before = (value, yaw)
        elif after is None:
            after = (value, yaw)
            break
    if before is not None and after is not None:
        gap = after[0] - before[0]
        if gap <= maximum_gap_s and gap > 1.0e-9:
            alpha = (stamp - before[0]) / gap
            delta = math.atan2(
                math.sin(after[1] - before[1]),
                math.cos(after[1] - before[1]),
            )
            return float(before[1] + alpha * delta), "INTERPOLATED"
    nearest = min(rows, key=lambda item: abs(item[0] - stamp))
    if abs(nearest[0] - stamp) <= maximum_gap_s:
        return float(nearest[1]), "NEAREST"
    return None, None


def assess_registration_quality(
    source_world,
    target_world,
    distances,
    maximum_correspondence_m,
    minimum_correspondences,
    minimum_inlier_ratio,
    minimum_planar_condition_ratio,
    minimum_normal_observability_ratio=0.0,
):
    """Measure correspondence support and geometric observability.

    This is a conservative rejection aid, not proof of global correctness.
    Repeated structures still require independent evaluation.
    """
    source_world = np.asarray(source_world, dtype=np.float64)
    target_world = np.asarray(target_world, dtype=np.float64)
    distances = np.asarray(distances, dtype=np.float64)
    valid = np.isfinite(distances) & (
        distances <= float(maximum_correspondence_m)
    )
    inlier_count = int(valid.sum())
    inlier_ratio = float(inlier_count) / max(1, len(source_world))
    eigenvalues = []
    condition_ratio = 0.0
    normal_observability_ratio = 0.0
    points = source_world[valid]
    if len(points) >= 3:
        centered = points - points.mean(axis=0)
        covariance = centered.T @ centered / max(1, len(points) - 1)
        eigenvalues = np.linalg.eigvalsh(covariance)[::-1]
        largest = float(eigenvalues[0])
        if largest > 0.0:
            condition_ratio = float(eigenvalues[1] / largest)
            normal_observability_ratio = float(eigenvalues[2] / largest)
    accepted = (
        inlier_count >= int(minimum_correspondences)
        and inlier_ratio >= float(minimum_inlier_ratio)
        and condition_ratio >= float(minimum_planar_condition_ratio)
        and normal_observability_ratio
        >= float(minimum_normal_observability_ratio)
    )
    return {
        "status": "ACCEPTED" if accepted else "REJECTED",
        "correspondences": inlier_count,
        "inlier_ratio": inlier_ratio,
        "planar_condition_ratio": condition_ratio,
        "normal_observability_ratio": normal_observability_ratio,
        "eigenvalues_desc": [float(value) for value in eigenvalues],
        "minimum_correspondences": int(minimum_correspondences),
        "minimum_inlier_ratio": float(minimum_inlier_ratio),
        "minimum_planar_condition_ratio": float(
            minimum_planar_condition_ratio
        ),
        "minimum_normal_observability_ratio": float(
            minimum_normal_observability_ratio
        ),
        "repeated_structure_proof": "NOT_AVAILABLE",
        "global_pose_correctness_proof": "NOT_AVAILABLE",
    }


def exchange_directories(left, right):
    """Atomically exchange two existing directories on the same filesystem."""
    left = Path(left)
    right = Path(right)
    libc = ctypes.CDLL(None, use_errno=True)
    renameat2 = getattr(libc, "renameat2", None)
    if renameat2 is None:
        raise OSError(
            errno.ENOTSUP,
            "renameat2 is unavailable; refusing non-atomic map promotion",
        )
    renameat2.argtypes = [
        ctypes.c_int,
        ctypes.c_char_p,
        ctypes.c_int,
        ctypes.c_char_p,
        ctypes.c_uint,
    ]
    renameat2.restype = ctypes.c_int
    at_fdcwd = -100
    rename_exchange = 2
    result = renameat2(
        at_fdcwd,
        os.fsencode(left),
        at_fdcwd,
        os.fsencode(right),
        rename_exchange,
    )
    if result != 0:
        error = ctypes.get_errno()
        raise OSError(error, os.strerror(error), str(left), str(right))


def promote_staged_directory(staging, target):
    """Promote a map with a single atomic exchange when target exists."""
    staging = Path(staging)
    target = Path(target)
    try:
        if target.exists():
            exchange_directories(staging, target)
            # After the exchange, staging contains the old complete map.
        else:
            os.replace(staging, target)
    finally:
        if staging.exists() and target.exists():
            shutil.rmtree(staging, ignore_errors=True)


def formal_map_write_allowed(target, formal, allow_overwrite):
    return allow_overwrite or Path(target).resolve() != Path(formal).resolve()


def load_contiguous_keyframe_scans(path):
    with np.load(Path(path), allow_pickle=False) as payload:
        if "points" not in payload or "offsets" not in payload:
            raise ValueError("keyframe scan archive requires points and offsets")
        points = np.asarray(payload["points"], dtype=np.float32)
        offsets = np.asarray(payload["offsets"], dtype=np.int64)
    if points.ndim != 2 or points.shape[1] != 3:
        raise ValueError("keyframe scan points must have shape (N, 3)")
    if offsets.ndim != 1 or len(offsets) < 2:
        raise ValueError("keyframe scan offsets must be a 1D boundary array")
    if offsets[0] != 0 or offsets[-1] != len(points):
        raise ValueError("keyframe scan offsets do not cover all points")
    if np.any(np.diff(offsets) < 0):
        raise ValueError("keyframe scan offsets must be monotonic")
    return [
        np.asarray(
            points[offsets[index] : offsets[index + 1]],
            dtype=np.float64,
        )
        for index in range(len(offsets) - 1)
    ]


def yaw_angle(matrix):
    return math.atan2(matrix[1, 0], matrix[0, 0])


def sensor_origin_in_map(pose, sensor_origin_base):
    pose = np.asarray(pose, dtype=np.float64)
    origin_base = np.asarray(sensor_origin_base, dtype=np.float64)
    return pose[:3, :3] @ origin_base + pose[:3, 3]


def blend_map_to_odom(
    current_map_to_odom,
    estimated_pose,
    scan_time_odom,
    correction_trust,
    maximum_translation_m,
    maximum_rotation_rad,
):
    """Blend a scan-time estimate without using a later odometry sample."""
    current = np.asarray(current_map_to_odom, dtype=np.float64)
    estimated = np.asarray(estimated_pose, dtype=np.float64)
    scan_odom = np.asarray(scan_time_odom, dtype=np.float64)
    if current.shape != (4, 4) or estimated.shape != (4, 4) or scan_odom.shape != (4, 4):
        raise ValueError("map/odometry blend inputs must be 4x4 matrices")
    trust = float(correction_trust)
    if not math.isfinite(trust) or not 0.0 <= trust <= 1.0:
        raise ValueError("correction trust must be finite and in [0, 1]")
    candidate = estimated @ inverse_transform(scan_odom)
    filtered_translation = current[:3, 3] + trust * (
        candidate[:3, 3] - current[:3, 3]
    )
    translation_norm = float(np.linalg.norm(filtered_translation))
    if translation_norm > float(maximum_translation_m):
        filtered_translation *= float(maximum_translation_m) / translation_norm
    relative_rotation = current[:3, :3].T @ candidate[:3, :3]
    rotation_delta = Rotation.from_matrix(relative_rotation).as_rotvec() * trust
    delta_norm = float(np.linalg.norm(rotation_delta))
    if delta_norm > float(maximum_rotation_rad):
        rotation_delta *= float(maximum_rotation_rad) / delta_norm
    result = np.eye(4)
    result[:3, :3] = current[:3, :3] @ Rotation.from_rotvec(
        rotation_delta
    ).as_matrix()
    result[:3, 3] = filtered_translation
    return result


def classify_stamp_sequence(previous, current, tolerance=1.0e-9):
    if previous is None:
        return "FIRST"
    delta = float(current) - float(previous)
    if delta > tolerance:
        return "FORWARD"
    if delta < -tolerance:
        return "BACKWARD"
    return "DUPLICATE"


def is_play_epoch_rollback(previous, current, threshold=0.5):
    return (
        previous is not None
        and float(current) + float(threshold) < float(previous)
    )


class SlamNode(Node):
    def __init__(self, **kwargs):
        super().__init__("sentry_slam", **kwargs)
        defaults = {
            "map_frame": "map",
            "odom_frame": "odom",
            "base_frame": "base_link",
            "lidar_frame": "mid360_link",
            "voxel_size_m": 0.12,
            "icp_max_correspondence_m": 0.65,
            "icp_iterations": 18,
            "icp_min_points": 120,
            "icp_min_inlier_ratio": 0.35,
            "icp_min_planar_condition_ratio": 1.0e-4,
            "icp_min_normal_observability_ratio": 1.0e-3,
            "map_voxel_size_m": 0.10,
            "map_max_points": 250000,
            "keyframe_translation_m": 0.20,
            "keyframe_rotation_rad": 0.30,
            "loop_search_radius_m": 1.20,
            "loop_min_age_s": 8.0,
            "enable_loop_closure": True,
            "loop_keyframe_voxel_size_m": 0.10,
            "loop_rmse_max_m": 0.08,
            "loop_min_correspondences": 100,
            "loop_correction_max_translation_m": 0.20,
            "loop_correction_max_rotation_rad": 0.20,
            "constrain_planar": True,
            "icp_correction_trust": 0.05,
            "max_accumulated_translation_m": 0.25,
            "max_accumulated_rotation_rad": 0.25,
            "imu_yaw_weight": 1.0,
            "max_odom_interpolation_gap_s": 0.15,
            "max_imu_interpolation_gap_s": 0.12,
            "enable_pose_graph": True,
            "pose_graph_optimize_online": False,
            "pose_graph_robust_loss": "soft_l1",
            "pose_graph_max_iterations": 100,
            "occupancy_resolution_m": 0.10,
            "occupancy_min_x_m": -8.0,
            "occupancy_max_x_m": 8.0,
            "occupancy_min_y_m": -6.0,
            "occupancy_max_y_m": 6.0,
            "occupancy_min_height_m": 0.12,
            "occupancy_max_height_m": 1.50,
            "occupancy_ray_stride": 1,
            "occupancy_free_log_odds": -0.35,
            "occupancy_occupied_log_odds": 0.75,
            "occupancy_clamp_min": -4.0,
            "occupancy_clamp_max": 4.0,
            "occupancy_occupied_threshold": 0.62,
            "occupancy_free_threshold": -0.85,
            "minimum_overwrite_keyframes": 20,
            "allow_legacy_pickle_keyframes": False,
            "formal_map_directory": (
                str(PROJECT_ROOT / "maps/rmul2027_3v3_v015_3")
            ),
            "allow_formal_map_overwrite": False,
            "profile_enabled": False,
            "profile_csv": (
                str(PROJECT_ROOT / "runs/slam_realtime/live_profile.csv")
            ),
            "map_directory": (
                str(PROJECT_ROOT / "maps/rmul2027_3v3_v015_3")
            ),
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        sensor_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=3,
        )
        reliable = QoSProfile(
            reliability=QoSReliabilityPolicy.RELIABLE,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=50,
        )
        self.map_points = np.empty((0, 3), dtype=np.float64)
        self.map_tree = None
        self.pose = np.eye(4)
        self.map_to_odom = np.eye(4)
        self.latest_odom_matrix = None
        self.latest_odom_stamp = None
        self.odom_history = deque(maxlen=100)
        self.imu_history = deque(maxlen=200)
        self.prediction_time_quality = "UNKNOWN"
        self.prediction_time_delta_s = None
        self.prediction_time_usable = False
        self.prediction_odom_matrix = None
        self.time_rejections = 0
        self.odom_backward_count = 0
        self.odom_duplicate_count = 0
        self.imu_backward_count = 0
        self.imu_duplicate_count = 0
        self.imu_yaw = None
        self.imu_stamp = None
        self.imu_yaw_offset = None
        self.imu_last_stamp = None
        self.imu_relative_yaw = 0.0
        self.last_cloud_stamp = None
        self.initialized = False
        self.frames = 0
        self.rejected = 0
        self.icp_rejections = 0
        self.last_icp_correction = None
        self.last_icp_quality = {}
        self.last_scan = None
        self.keyframes = []
        self.keyframe_scans = []
        self.loop_candidates = []
        self.loop_closures = []
        self.closed_loop_candidates = set()
        self.pose_graph_edges = []
        self.pose_graph_history = []
        self._pose_graph_dirty = False
        self._last_backend_ms = 0.0
        self._last_cloud_callback_wall = None
        self._profile_stream = None
        self._profile_writer = None
        if bool(self.get_parameter("profile_enabled").value):
            profile_path = Path(
                self.get_parameter("profile_csv").value
            )
            profile_path.parent.mkdir(parents=True, exist_ok=True)
            self._profile_stream = profile_path.open(
                "w", encoding="utf-8", newline=""
            )
            self._profile_writer = csv.DictWriter(
                self._profile_stream,
                fieldnames=(
                    "wall_s",
                    "stamp_s",
                    "callback_gap_s",
                    "preprocess_ms",
                    "predict_ms",
                    "icp_ms",
                    "keyframe_ms",
                    "backend_ms",
                    "map_update_ms",
                    "occupancy_ms",
                    "publish_ms",
                    "total_ms",
                    "scan_points",
                    "keyframes",
                    "pose_graph_edges",
                ),
                lineterminator="\n",
            )
            self._profile_writer.writeheader()
        self.occupancy_log_odds = None
        self.occupancy_observed = None
        self.occupancy_origin_legacy_keyframes = 0
        self.occupancy_origin_missing_frames = 0
        self.occupancy_origin_quality = "UNKNOWN"
        self.tf_buffer = Buffer(cache_time=Duration(seconds=30.0))
        self.static_transforms = []
        self.path = NavPath()
        self.path.header.frame_id = self.get_parameter("map_frame").value
        self.cloud_subscription = self.create_subscription(
            PointCloud2,
            "/sentry/slam/points_filtered",
            self.on_cloud,
            sensor_qos,
        )
        reliable_tf = QoSProfile(
            reliability=QoSReliabilityPolicy.RELIABLE,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=50,
        )
        static_tf = QoSProfile(
            reliability=QoSReliabilityPolicy.RELIABLE,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=100,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(TFMessage, "/tf", self.on_tf, reliable_tf)
        self.create_subscription(
            TFMessage, "/tf_static", self.on_tf_static, static_tf
        )
        self.create_subscription(
            Odometry, "/sentry/odom", self.on_odom, reliable
        )
        self.create_subscription(Imu, "/sentry/imu", self.on_imu, sensor_qos)
        self.map_publisher = self.create_publisher(
            PointCloud2, "/sentry/slam/map_points", 2
        )
        self.local_map_publisher = self.create_publisher(
            PointCloud2, "/sentry/slam/local_map", 2
        )
        self.keyframe_publisher = self.create_publisher(
            PointCloud2, "/sentry/slam/keyframes", 2
        )
        self.odom_publisher = self.create_publisher(
            Odometry, "/sentry/slam/odom", reliable
        )
        self.path_publisher = self.create_publisher(
            NavPath, "/sentry/slam/path", reliable
        )
        self.status_publisher = self.create_publisher(
            String, "/sentry/slam/status", 10
        )
        self.diagnostics_publisher = self.create_publisher(
            String, "/sentry/slam/diagnostics", 10
        )
        self.loop_publisher = self.create_publisher(
            String, "/sentry/slam/loop_closures", 10
        )
        marker_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.loop_marker_publisher = self.create_publisher(
            MarkerArray, "/sentry/slam/loop_markers", marker_qos
        )
        self.occupancy_publisher = self.create_publisher(
            OccupancyGrid, "/map", 2
        )
        self.tf_broadcaster = TransformBroadcaster(self)
        self.create_service(Trigger, "/sentry/slam/save_map", self.save_map)
        self.create_service(Trigger, "/sentry/slam/load_map", self.load_map)
        self.create_service(
            Trigger, "/sentry/slam/relocalize", self.relocalize
        )
        self.create_service(Trigger, "/sentry/slam/reset", self.reset_slam)

    def clear_slam_state(self):
        self.map_points = np.empty((0, 3), dtype=np.float64)
        self.map_tree = None
        self.pose = np.eye(4)
        self.map_to_odom = np.eye(4)
        self.latest_odom_matrix = None
        self.latest_odom_stamp = None
        self.odom_history.clear()
        self.imu_history.clear()
        self.prediction_time_quality = "UNKNOWN"
        self.prediction_time_delta_s = None
        self.prediction_time_usable = False
        self.prediction_odom_matrix = None
        self.time_rejections = 0
        self.odom_backward_count = 0
        self.odom_duplicate_count = 0
        self.imu_backward_count = 0
        self.imu_duplicate_count = 0
        self.imu_yaw = None
        self.imu_stamp = None
        self.imu_yaw_offset = None
        self.imu_last_stamp = None
        self.imu_relative_yaw = 0.0
        self.last_cloud_stamp = None
        self.last_scan = None
        self.initialized = False
        self.frames = 0
        self.rejected = 0
        self.icp_rejections = 0
        self.last_icp_correction = None
        self.last_icp_quality = {}
        self.keyframes = []
        self.keyframe_scans = []
        self.loop_candidates = []
        self.loop_closures = []
        self.closed_loop_candidates = set()
        self.pose_graph_edges = []
        self.pose_graph_history = []
        self.occupancy_log_odds = None
        self.occupancy_observed = None
        self.occupancy_origin_legacy_keyframes = 0
        self.occupancy_origin_missing_frames = 0
        self.occupancy_origin_quality = "UNKNOWN"
        self.path.poses = []
        clear_marker = Marker()
        clear_marker.header.frame_id = self.get_parameter("map_frame").value
        clear_marker.action = Marker.DELETEALL
        self.loop_marker_publisher.publish(MarkerArray(markers=[clear_marker]))

    def reset_slam(self, _request, response):
        self.clear_slam_state()
        response.success = True
        response.message = "SLAM map, pose, keyframes and loop state cleared"
        return response

    def on_odom(self, message):
        position = message.pose.pose.position
        rotation = message.pose.pose.orientation
        stamp_value = stamp_seconds(message.header.stamp)
        matrix = transform_matrix(
            [position.x, position.y, position.z],
            [rotation.x, rotation.y, rotation.z, rotation.w],
        )
        order = classify_stamp_sequence(self.latest_odom_stamp, stamp_value)
        if order == "BACKWARD":
            self.odom_backward_count += 1
            self.odom_history.clear()
        elif order == "DUPLICATE":
            self.odom_duplicate_count += 1
            return
        self.latest_odom_stamp = stamp_value
        self.latest_odom_matrix = matrix
        self.odom_history.append((stamp_value, matrix))
        # Publish the same transform owners at wheel-odometry cadence so
        # time-stamped fusion lookups do not have to wait for the next LiDAR
        # scan. This still uses only the estimated/SLAM-owned transforms.
        if self.initialized:
            self.publish_transform(
                self.get_parameter("map_frame").value,
                self.get_parameter("odom_frame").value,
                self.map_to_odom,
                message.header.stamp,
            )
        self.publish_transform(
            self.get_parameter("odom_frame").value,
            self.get_parameter("base_frame").value,
            self.latest_odom_matrix,
            message.header.stamp,
        )

    def on_imu(self, message):
        stamp_value = stamp_seconds(message.header.stamp)
        order = classify_stamp_sequence(self.imu_last_stamp, stamp_value)
        if order == "BACKWARD":
            self.imu_backward_count += 1
            self.imu_history.clear()
            self.imu_relative_yaw = 0.0
            self.imu_yaw = 0.0
            self.imu_yaw_offset = None
        elif order == "DUPLICATE":
            self.imu_duplicate_count += 1
            return
        if self.imu_last_stamp is not None:
            dt = stamp_value - self.imu_last_stamp
            if 0.0 < dt <= 0.20 and math.isfinite(
                float(message.angular_velocity.z)
            ):
                delta = -float(message.angular_velocity.z) * dt
                self.imu_relative_yaw = math.atan2(
                    math.sin(self.imu_relative_yaw + delta),
                    math.cos(self.imu_relative_yaw + delta),
                )
        self.imu_last_stamp = stamp_value
        self.imu_yaw = self.imu_relative_yaw
        self.imu_stamp = stamp_value
        self.imu_history.append((stamp_value, self.imu_relative_yaw))
        if self.imu_yaw_offset is None:
            odom_at_imu, _ = interpolate_stamped_transform(
                self.odom_history,
                stamp_value,
                float(
                    self.get_parameter(
                        "max_odom_interpolation_gap_s"
                    ).value
                ),
            )
            if odom_at_imu is not None:
                self.imu_yaw_offset = (
                    yaw_angle(odom_at_imu) - self.imu_yaw
                )

    def on_tf(self, message):
        for transform in message.transforms:
            self.tf_buffer.set_transform(transform, "v015_slam")

    def on_tf_static(self, message):
        for transform in message.transforms:
            self.static_transforms.append(transform)
            self.tf_buffer.set_transform_static(
                transform, "v015_slam_static"
            )

    def reset_tf_buffer_for_epoch(self):
        self.tf_buffer = Buffer(cache_time=Duration(seconds=30.0))
        for transform in self.static_transforms:
            self.tf_buffer.set_transform_static(
                transform, "v015_slam_static_replay"
            )

    def lidar_origin_in_base(self, stamp_value):
        try:
            transform = self.tf_buffer.lookup_transform(
                self.get_parameter("base_frame").value,
                self.get_parameter("lidar_frame").value,
                Time(nanoseconds=int(round(stamp_value * 1.0e9))),
                timeout=Duration(seconds=0.05),
            )
        except (TransformException, ValueError):
            return None, "MISSING"
        translation = transform.transform.translation
        return (
            np.asarray(
                [translation.x, translation.y, translation.z],
                dtype=float,
            ),
            "MEASUREMENT_TIME_TF",
        )

    def predict(self, stamp_value):
        self.prediction_odom_matrix = None
        if self.latest_odom_matrix is None:
            self.prediction_time_quality = "NO_ODOM"
            self.prediction_time_usable = False
            return None
        odom_matrix, odom_quality = interpolate_stamped_transform(
            self.odom_history,
            stamp_value,
            float(self.get_parameter("max_odom_interpolation_gap_s").value),
        )
        if odom_matrix is None:
            self.prediction_time_quality = "ODOM_OUT_OF_GAP_REJECTED"
            self.prediction_time_delta_s = float(
                stamp_value - self.latest_odom_stamp
            )
            self.prediction_time_usable = False
            return None
        self.prediction_time_delta_s = float(
            stamp_value - self.latest_odom_stamp
        )
        predicted = self.map_to_odom @ odom_matrix
        imu_yaw, imu_quality = interpolate_stamped_yaw(
            self.imu_history,
            stamp_value,
            float(self.get_parameter("max_imu_interpolation_gap_s").value),
        )
        if imu_yaw is not None and self.imu_yaw_offset is not None:
            wheel_yaw = yaw_angle(predicted)
            imu_target = imu_yaw + self.imu_yaw_offset
            delta = math.atan2(
                math.sin(imu_target - wheel_yaw),
                math.cos(imu_target - wheel_yaw),
            )
            fused_yaw = wheel_yaw + float(
                self.get_parameter("imu_yaw_weight").value
            ) * delta
            predicted[:3, :3] = np.array(
                [
                    [math.cos(fused_yaw), -math.sin(fused_yaw), 0.0],
                    [math.sin(fused_yaw), math.cos(fused_yaw), 0.0],
                    [0.0, 0.0, 1.0],
                ]
            )
        self.prediction_time_quality = (
            f"{odom_quality}+IMU_{imu_quality or 'OUT_OF_GAP'}"
        )
        self.prediction_time_usable = True
        self.prediction_odom_matrix = odom_matrix
        return predicted

    def icp(self, source, initial_pose):
        if self.map_tree is None or len(source) < 8:
            return initial_pose.copy(), None, 0, []
        current = initial_pose.copy()
        max_distance = float(
            self.get_parameter("icp_max_correspondence_m").value
        )
        history = []
        for _ in range(int(self.get_parameter("icp_iterations").value)):
            transformed = (
                current[:3, :3] @ source.T
            ).T + current[:3, 3]
            distances, indices = self.map_tree.query(transformed, k=1)
            mask = np.isfinite(distances) & (distances < max_distance)
            if mask.sum() < int(self.get_parameter("icp_min_points").value):
                return current, None, int(mask.sum()), history
            selected_distances = distances[mask]
            trim = float(np.percentile(selected_distances, 85))
            mask &= distances <= trim
            current_points = transformed[mask]
            target_points = self.map_points[indices[mask]]
            if len(current_points) < max(
                3, int(self.get_parameter("icp_min_points").value)
            ):
                return current, None, int(mask.sum()), history
            source_mean = current_points.mean(axis=0)
            target_mean = target_points.mean(axis=0)
            covariance = (
                (current_points - source_mean).T
                @ (target_points - target_mean)
            )
            u, _, vt = np.linalg.svd(covariance)
            rotation = vt.T @ u.T
            if np.linalg.det(rotation) < 0:
                vt[-1, :] *= -1
                rotation = vt.T @ u.T
            translation = target_mean - rotation @ source_mean
            delta = np.eye(4)
            delta[:3, :3] = rotation
            delta[:3, 3] = translation
            current = delta @ current
            rmse = float(
                np.sqrt(
                    np.mean(
                        np.minimum(selected_distances, trim) ** 2
                    )
                )
            )
            history.append(
                {
                    "iteration": len(history) + 1,
                    "correspondences": int(mask.sum()),
                    "rmse_m": rmse,
                }
            )
            if (
                np.linalg.norm(rotation - np.eye(3)) < 1.0e-5
                and np.linalg.norm(translation) < 1.0e-5
            ):
                break
        transformed = (
            current[:3, :3] @ source.T
        ).T + current[:3, 3]
        distances, _ = self.map_tree.query(transformed, k=1)
        rmse = float(np.sqrt(np.mean(np.minimum(distances, max_distance) ** 2)))
        return current, rmse, int(
            (distances < max_distance).sum()
        ), history

    def update_map(self, world_points):
        if len(self.map_points) == 0:
            combined = world_points
        else:
            combined = np.vstack((self.map_points, world_points))
        combined = voxel_downsample(
            combined,
            float(self.get_parameter("map_voxel_size_m").value),
        )
        maximum = int(self.get_parameter("map_max_points").value)
        if len(combined) > maximum:
            stride = max(1, math.ceil(len(combined) / maximum))
            combined = combined[::stride]
        self.map_points = combined
        self.map_tree = cKDTree(self.map_points)

    def icp_to_keyframe(self, source, target_points, initial_pose):
        target_tree = cKDTree(target_points)
        current = initial_pose.copy()
        max_distance = float(
            self.get_parameter("icp_max_correspondence_m").value
        )
        minimum = int(self.get_parameter("loop_min_correspondences").value)
        for _ in range(int(self.get_parameter("icp_iterations").value)):
            transformed = (
                current[:3, :3] @ source.T
            ).T + current[:3, 3]
            distances, indices = target_tree.query(transformed, k=1)
            mask = np.isfinite(distances) & (distances < max_distance)
            if mask.sum() < minimum:
                return current, None, int(mask.sum())
            trim = float(np.percentile(distances[mask], 85))
            mask &= distances <= trim
            current_points = transformed[mask]
            target_matches = target_points[indices[mask]]
            if len(current_points) < minimum:
                return current, None, int(mask.sum())
            source_mean = current_points.mean(axis=0)
            target_mean = target_matches.mean(axis=0)
            covariance = (
                (current_points - source_mean).T
                @ (target_matches - target_mean)
            )
            u, _, vt = np.linalg.svd(covariance)
            rotation = vt.T @ u.T
            if np.linalg.det(rotation) < 0:
                vt[-1, :] *= -1
                rotation = vt.T @ u.T
            translation = target_mean - rotation @ source_mean
            delta = np.eye(4)
            delta[:3, :3] = rotation
            delta[:3, 3] = translation
            current = delta @ current
            if (
                np.linalg.norm(rotation - np.eye(3)) < 1.0e-5
                and np.linalg.norm(translation) < 1.0e-5
            ):
                break
        transformed = (
            current[:3, :3] @ source.T
        ).T + current[:3, 3]
        distances, _ = target_tree.query(transformed, k=1)
        valid = np.isfinite(distances) & (distances < max_distance)
        if valid.sum() == 0:
            return current, None, 0
        trim = float(np.percentile(distances[valid], 85))
        inliers = valid & (distances <= trim)
        if inliers.sum() == 0:
            return current, None, 0
        rmse = float(
            np.sqrt(
                np.mean(
                    distances[inliers] ** 2
                )
            )
        )
        return current, rmse, int(inliers.sum())

    def verify_loop_candidate(self, stamp_value, source, initial_pose):
        if source is None or not self.keyframes or self.keyframe_scans is None:
            return None
        age_min = float(self.get_parameter("loop_min_age_s").value)
        radius = float(self.get_parameter("loop_search_radius_m").value)
        candidates = []
        for index, candidate in enumerate(self.keyframes):
            age = stamp_value - float(candidate["stamp_s"])
            distance = float(
                np.linalg.norm(
                    initial_pose[:3, 3]
                    - np.asarray(candidate["position"], dtype=float)
                )
            )
            if age >= age_min and distance <= radius:
                candidates.append((distance, age, index, candidate))
        if not candidates:
            return None
        _, _, index, candidate = min(candidates, key=lambda row: row[0])
        identity = (int(candidate["stamp_s"] * 1e9), self.frames)
        if index >= len(self.keyframe_scans):
            return None
        if index in self.closed_loop_candidates:
            return None
        candidate_scan = self.keyframe_scans[index]
        if len(candidate_scan) < int(
            self.get_parameter("loop_min_correspondences").value
        ):
            return None
        candidate_pose = np.asarray(candidate["pose"], dtype=float)
        target_points = (
            candidate_pose[:3, :3] @ candidate_scan.T
        ).T + candidate_pose[:3, 3]
        refined, rmse, correspondences = self.icp_to_keyframe(
            source, target_points, initial_pose
        )
        correction = inverse_transform(initial_pose) @ refined
        translation = float(np.linalg.norm(correction[:3, 3]))
        rotation = float(
            np.linalg.norm(
                Rotation.from_matrix(correction[:3, :3]).as_rotvec()
            )
        )
        accepted = (
            rmse is not None
            and rmse <= float(self.get_parameter("loop_rmse_max_m").value)
            and correspondences
            >= int(self.get_parameter("loop_min_correspondences").value)
            and translation
            <= float(
                self.get_parameter(
                    "loop_correction_max_translation_m"
                ).value
            )
            and rotation
            <= float(
                self.get_parameter(
                    "loop_correction_max_rotation_rad"
                ).value
            )
        )
        event = {
            "status": "ACCEPTED" if accepted else "REJECTED",
            "stamp_s": float(stamp_value),
            "candidate_stamp_s": float(candidate["stamp_s"]),
            "candidate_index": index,
            "age_s": float(stamp_value - candidate["stamp_s"]),
            "distance_m": float(
                np.linalg.norm(
                    initial_pose[:3, 3]
                    - candidate_pose[:3, 3]
                )
            ),
            "correspondences": int(correspondences),
            "rmse_m": rmse,
            "correction_translation_m": translation,
            "correction_rotation_rad": rotation,
            "method": "REAL_SCAN_TO_KEYFRAME_ICP",
            "ground_truth_used": False,
            "pose_graph_optimization": False,
            "identity": identity,
        }
        self.loop_candidates.append(event)
        if accepted:
            self.closed_loop_candidates.add(index)
            self.loop_closures.append(event)
            self.pose = refined
            if self.latest_odom_matrix is not None:
                self.map_to_odom = refined @ inverse_transform(
                    self.latest_odom_matrix
                )
            marker = Marker()
            marker.header.frame_id = self.get_parameter("map_frame").value
            marker.header.stamp = self.get_clock().now().to_msg()
            marker.ns = "v015_loop_closure"
            marker.id = len(self.loop_closures)
            marker.type = Marker.LINE_STRIP
            marker.action = Marker.ADD
            marker.scale.x = 0.035
            marker.color.r = 0.95
            marker.color.g = 0.15
            marker.color.b = 0.95
            marker.color.a = 1.0
            marker.pose.orientation.w = 1.0
            marker.points.extend(
                [
                    Point(
                        x=float(candidate_pose[0, 3]),
                        y=float(candidate_pose[1, 3]),
                        z=float(candidate_pose[2, 3]) + 0.04,
                    ),
                    Point(
                        x=float(refined[0, 3]),
                        y=float(refined[1, 3]),
                        z=float(refined[2, 3]) + 0.04,
                    ),
                ]
            )
            self.loop_marker_publisher.publish(MarkerArray(markers=[marker]))
        self.loop_publisher.publish(String(data=json.dumps(event)))
        return event

    @staticmethod
    def relative_pose(parent, child):
        return inverse_transform(parent) @ child

    @staticmethod
    def relative_pose_xyyaw(parent, child):
        relative = inverse_transform(parent) @ child
        return np.array(
            [
                relative[0, 3],
                relative[1, 3],
                yaw_angle(relative),
            ],
            dtype=np.float64,
        )

    @staticmethod
    def pose_from_xyyaw(values, z=0.0):
        x, y, theta = (float(value) for value in values)
        matrix = np.eye(4)
        matrix[:3, :3] = Rotation.from_euler(
            "z", theta
        ).as_matrix()
        matrix[:2, 3] = [x, y]
        matrix[2, 3] = z
        return matrix

    def optimize_pose_graph(self, trigger="accepted_loop"):
        if (
            not bool(self.get_parameter("enable_pose_graph").value)
            or len(self.keyframes) < 2
            or not self.pose_graph_edges
        ):
            return None
        started = time.monotonic()
        before_poses = [
            np.asarray(row["pose"], dtype=np.float64).copy()
            for row in self.keyframes
        ]
        initial = np.asarray(
            [
                [pose[0, 3], pose[1, 3], yaw_angle(pose)]
                for pose in before_poses
            ],
            dtype=np.float64,
        )
        free = initial[1:].reshape(-1)
        edges = []
        for edge in self.pose_graph_edges:
            source = int(edge["source"])
            target = int(edge["target"])
            if 0 <= source < len(initial) and 0 <= target < len(initial):
                edges.append(
                    {
                        **edge,
                        "measurement_xyyaw": self.relative_pose_xyyaw(
                            before_poses[source], before_poses[target]
                        )
                        if edge["measurement"] is None
                        else np.asarray(
                            edge["measurement"], dtype=np.float64
                        ),
                    }
                )

        def unpack(values):
            poses = np.vstack((initial[0], values.reshape(-1, 3)))
            return poses

        def residual(values):
            poses = unpack(values)
            residuals = []
            for edge in edges:
                source = int(edge["source"])
                target = int(edge["target"])
                delta_world = poses[target, :2] - poses[source, :2]
                source_yaw = poses[source, 2]
                predicted = np.array(
                    [
                        math.cos(source_yaw) * delta_world[0]
                        + math.sin(source_yaw) * delta_world[1],
                        -math.sin(source_yaw) * delta_world[0]
                        + math.cos(source_yaw) * delta_world[1],
                        math.atan2(
                            math.sin(
                                poses[target, 2] - poses[source, 2]
                            ),
                            math.cos(
                                poses[target, 2] - poses[source, 2]
                            ),
                        ),
                    ]
                )
                measurement = edge["measurement_xyyaw"]
                delta = predicted - measurement
                delta[2] = math.atan2(
                    math.sin(delta[2]), math.cos(delta[2])
                )
                weight = math.sqrt(float(edge.get("weight", 1.0)))
                residuals.extend((weight * delta).tolist())
            return np.asarray(residuals, dtype=np.float64)

        cost_before = float(np.sum(residual(free) ** 2))
        optimization = least_squares(
            residual,
            free,
            loss=str(self.get_parameter("pose_graph_robust_loss").value),
            max_nfev=int(
                self.get_parameter("pose_graph_max_iterations").value
            ),
            xtol=1.0e-10,
            ftol=1.0e-10,
            gtol=1.0e-10,
        )
        optimized = unpack(optimization.x)
        cost_after = float(np.sum(residual(optimization.x) ** 2))
        updates = [
            {
                "keyframe": index,
                "before_pose": before_poses[index].tolist(),
                "after_pose": self.pose_from_xyyaw(
                    optimized[index], before_poses[index][2, 3]
                ).tolist(),
                "translation_change_m": float(
                    np.linalg.norm(
                        optimized[index, :2]
                        - initial[index, :2]
                    )
                ),
                "rotation_change_rad": float(
                    abs(
                        math.atan2(
                            math.sin(optimized[index, 2] - initial[index, 2]),
                            math.cos(optimized[index, 2] - initial[index, 2]),
                        )
                    )
                ),
            }
            for index in range(len(initial))
        ]
        for index, row in enumerate(self.keyframes):
            row["pose"] = self.pose_from_xyyaw(
                optimized[index], before_poses[index][2, 3]
            ).tolist()
            row["position"] = [
                float(optimized[index, 0]),
                float(optimized[index, 1]),
                float(before_poses[index][2, 3]),
            ]
            row["yaw_rad"] = float(optimized[index, 2])
            row["optimized"] = True
        self.pose = np.asarray(self.keyframes[-1]["pose"], dtype=np.float64)
        if self.latest_odom_matrix is not None:
            self.map_to_odom = self.pose @ inverse_transform(
                self.latest_odom_matrix
            )
        self.rebuild_map_from_keyframes()
        elapsed_ms = (time.monotonic() - started) * 1000.0
        self._last_backend_ms = elapsed_ms
        event = {
            "status": "POSE_GRAPH_OPTIMIZED",
            "trigger": trigger,
            "keyframe_count": len(self.keyframes),
            "edge_count": len(edges),
            "odometry_edge_count": sum(
                edge["type"] == "odometry" for edge in edges
            ),
            "loop_edge_count": sum(
                edge["type"] == "loop_closure" for edge in edges
            ),
            "cost_before": cost_before,
            "cost_after": cost_after,
            "iterations": int(optimization.nfev),
            "success": bool(optimization.success),
            "optimization_time_ms": elapsed_ms,
            "updates": updates,
            "ground_truth_used": False,
        }
        self.pose_graph_history.append(event)
        self.loop_publisher.publish(String(data=json.dumps(event)))
        return event

    def rebuild_map_from_keyframes(self):
        clouds = []
        for keyframe, scan in zip(
            self.keyframes, self.keyframe_scans, strict=False
        ):
            if scan is None or len(scan) == 0:
                continue
            pose = np.asarray(keyframe["pose"], dtype=np.float64)
            clouds.append(scan @ pose[:3, :3].T + pose[:3, 3])
        if clouds:
            combined = voxel_downsample(
                np.vstack(clouds),
                float(self.get_parameter("map_voxel_size_m").value),
            )
            self.map_points = combined
            self.map_tree = cKDTree(combined)
        self.rebuild_occupancy_from_keyframes()

    def occupancy_arrays(self):
        resolution = float(
            self.get_parameter("occupancy_resolution_m").value
        )
        minimum = np.array(
            [
                float(self.get_parameter("occupancy_min_x_m").value),
                float(self.get_parameter("occupancy_min_y_m").value),
            ]
        )
        maximum = np.array(
            [
                float(self.get_parameter("occupancy_max_x_m").value),
                float(self.get_parameter("occupancy_max_y_m").value),
            ]
        )
        width, height = np.maximum(
            np.ceil((maximum - minimum) / resolution).astype(int), 1
        )
        if (
            self.occupancy_log_odds is None
            or self.occupancy_log_odds.shape != (height, width)
        ):
            self.occupancy_log_odds = np.zeros(
                (height, width), dtype=np.float32
            )
            self.occupancy_observed = np.zeros(
                (height, width), dtype=bool
            )
        return minimum, resolution, width, height

    @staticmethod
    def bresenham(start, end):
        x0, y0 = int(start[0]), int(start[1])
        x1, y1 = int(end[0]), int(end[1])
        dx = abs(x1 - x0)
        sx = 1 if x0 < x1 else -1
        dy = -abs(y1 - y0)
        sy = 1 if y0 < y1 else -1
        error = dx + dy
        points = []
        while True:
            points.append((x0, y0))
            if x0 == x1 and y0 == y1:
                break
            twice = 2 * error
            if twice >= dy:
                error += dy
                x0 += sx
            if twice <= dx:
                error += dx
                y0 += sy
        return points

    def integrate_occupancy(self, points_world, sensor_origin):
        minimum, resolution, width, height = self.occupancy_arrays()
        min_z = float(self.get_parameter("occupancy_min_height_m").value)
        max_z = float(self.get_parameter("occupancy_max_height_m").value)
        valid = np.isfinite(points_world).all(axis=1)
        selected = np.flatnonzero(valid)
        stride = max(
            1, int(self.get_parameter("occupancy_ray_stride").value)
        )
        selected = selected[::stride]
        origin = np.asarray(sensor_origin, dtype=float)
        free_delta = float(
            self.get_parameter("occupancy_free_log_odds").value
        )
        occupied_delta = float(
            self.get_parameter("occupancy_occupied_log_odds").value
        )
        clamp_min = float(
            self.get_parameter("occupancy_clamp_min").value
        )
        clamp_max = float(
            self.get_parameter("occupancy_clamp_max").value
        )
        for index in selected:
            endpoint_world = points_world[index]
            delta = endpoint_world - origin
            if abs(delta[2]) < 1.0e-12:
                if origin[2] < min_z or origin[2] > max_z:
                    continue
                enter_t, exit_t = 0.0, 1.0
            else:
                low_t = (min_z - origin[2]) / delta[2]
                high_t = (max_z - origin[2]) / delta[2]
                enter_t = max(0.0, min(low_t, high_t))
                exit_t = min(1.0, max(low_t, high_t))
            if enter_t >= exit_t:
                continue
            entry_world = origin + enter_t * delta
            exit_world = origin + exit_t * delta
            origin_cell = np.floor(
                (entry_world[:2] - minimum) / resolution
            ).astype(int)
            endpoint = np.floor(
                (exit_world[:2] - minimum) / resolution
            ).astype(int)
            if not (
                0 <= endpoint[0] < width and 0 <= endpoint[1] < height
            ):
                continue
            endpoint_is_occupied = (
                exit_t >= 1.0 - 1.0e-9
                and min_z <= endpoint_world[2] <= max_z
            )
            ray = self.bresenham(origin_cell, endpoint)
            free_cells = ray[:-1] if endpoint_is_occupied else ray
            for cell in free_cells:
                x, y = cell
                if 0 <= x < width and 0 <= y < height:
                    self.occupancy_log_odds[y, x] = np.clip(
                        self.occupancy_log_odds[y, x] + free_delta,
                        clamp_min,
                        clamp_max,
                    )
                    self.occupancy_observed[y, x] = True
            if endpoint_is_occupied:
                x, y = endpoint
                self.occupancy_log_odds[y, x] = np.clip(
                    self.occupancy_log_odds[y, x] + occupied_delta,
                    clamp_min,
                    clamp_max,
                )
                self.occupancy_observed[y, x] = True

    def rebuild_occupancy_from_keyframes(self):
        self.occupancy_log_odds = None
        self.occupancy_observed = None
        self.occupancy_origin_legacy_keyframes = 0
        self.occupancy_arrays()
        for keyframe, scan in zip(
            self.keyframes, self.keyframe_scans, strict=False
        ):
            if scan is None or len(scan) == 0:
                continue
            pose = np.asarray(keyframe["pose"], dtype=np.float64)
            world = scan @ pose[:3, :3].T + pose[:3, 3]
            origin_base = keyframe.get("sensor_origin_base")
            if origin_base is None or len(origin_base) != 3:
                self.occupancy_origin_legacy_keyframes += 1
                continue
            sensor_origin_world = sensor_origin_in_map(pose, origin_base)
            self.integrate_occupancy(world, sensor_origin_world)

    def register_keyframe(
        self,
        stamp_value,
        source=None,
        sensor_origin_base=None,
        origin_quality="MISSING",
    ):
        position = self.pose[:3, 3]
        current_yaw = yaw_angle(self.pose)
        previous_index = len(self.keyframes) - 1
        predicted_pose = self.pose.copy()
        odometry_measurement = (
            self.relative_pose_xyyaw(
                np.asarray(self.keyframes[-1]["pose"], dtype=np.float64),
                predicted_pose,
            )
            if self.keyframes
            else None
        )
        should_add = not self.keyframes
        if self.keyframes:
            last = self.keyframes[-1]
            translation = float(
                np.linalg.norm(position - np.asarray(last["position"]))
            )
            angle = abs(
                math.atan2(
                    math.sin(current_yaw - last["yaw_rad"]),
                    math.cos(current_yaw - last["yaw_rad"]),
                )
            )
            should_add = (
                translation
                >= float(self.get_parameter("keyframe_translation_m").value)
                or angle
                >= float(self.get_parameter("keyframe_rotation_rad").value)
            )
        if should_add and bool(
            self.get_parameter("enable_loop_closure").value
        ):
            loop_event = self.verify_loop_candidate(
                stamp_value, source, self.pose.copy()
            )
            position = self.pose[:3, 3]
            current_yaw = yaw_angle(self.pose)
        else:
            loop_event = None
        if should_add:
            self.keyframes.append(
                {
                    "stamp_s": float(stamp_value),
                    "position": position.tolist(),
                    "yaw_rad": float(current_yaw),
                    "pose": self.pose.tolist(),
                    "sensor_origin_base": (
                        np.asarray(
                            sensor_origin_base, dtype=float
                        ).tolist()
                        if sensor_origin_base is not None
                        else None
                    ),
                    "sensor_origin_quality": origin_quality,
                }
            )
            if source is not None:
                self.keyframe_scans.append(
                    voxel_downsample(
                        source,
                        float(
                            self.get_parameter(
                                "loop_keyframe_voxel_size_m"
                            ).value
                        ),
                    )
                )
            current_index = len(self.keyframes) - 1
            if previous_index >= 0:
                self.pose_graph_edges.append(
                    {
                        "source": previous_index,
                        "target": current_index,
                        "type": "odometry",
                        "method": "ODOMETRY_PREDICTED_RELATIVE_POSE",
                        "measurement": (
                            odometry_measurement.tolist()
                            if odometry_measurement is not None
                            else None
                        ),
                        "weight": 5.0,
                        "ground_truth_used": False,
                    }
                )
            if loop_event is not None and loop_event["status"] == "ACCEPTED":
                source_index = int(loop_event["candidate_index"])
                self.pose_graph_edges.append(
                    {
                        "source": source_index,
                        "target": current_index,
                        "type": "loop_closure",
                        "method": loop_event["method"],
                        "measurement": self.relative_pose_xyyaw(
                            np.asarray(
                                self.keyframes[source_index]["pose"],
                                dtype=np.float64,
                            ),
                            np.asarray(
                                self.keyframes[current_index]["pose"],
                                dtype=np.float64,
                            ),
                        ).tolist(),
                        "weight": 2.0,
                        "rmse_m": loop_event["rmse_m"],
                        "ground_truth_used": False,
                    }
                )
                if bool(
                    self.get_parameter("pose_graph_optimize_online").value
                ):
                    self.optimize_pose_graph("accepted_loop")
                else:
                    self._pose_graph_dirty = True

    def on_cloud(self, cloud):
        started = time.monotonic()
        callback_gap = (
            None
            if self._last_cloud_callback_wall is None
            else max(0.0, started - self._last_cloud_callback_wall)
        )
        self._last_cloud_callback_wall = started
        stamp_value = stamp_seconds(cloud.header.stamp)
        try:
            source = read_xyz_points(cloud)
        except ValueError as exc:
            self.status_publisher.publish(String(data=json.dumps({
                "status": "INVALID_CLOUD_DROPPED", "error": str(exc),
                "stamp_s": stamp_value,
            })))
            return
        finite = np.isfinite(source).all(axis=1)
        if not finite.all():
            self.status_publisher.publish(String(data=json.dumps({
                "status": "NONFINITE_CLOUD_POINTS_DROPPED",
                "invalid_points": int((~finite).sum()), "stamp_s": stamp_value,
            })))
            source = source[finite]
        if is_play_epoch_rollback(self.last_cloud_stamp, stamp_value):
            self.reset_tf_buffer_for_epoch()
            self.clear_slam_state()
            return
        self.last_cloud_stamp = stamp_value
        if self.latest_odom_matrix is None:
            return
        source = voxel_downsample(
            source,
            float(self.get_parameter("voxel_size_m").value),
        )
        preprocess_done = time.monotonic()
        if len(source) < 20:
            return
        self.last_scan = source
        predicted = self.predict(stamp_value)
        predict_done = time.monotonic()
        if predicted is None or not self.prediction_time_usable:
            self.time_rejections += 1
            self.status_publisher.publish(
                String(
                    data=json.dumps(
                        {
                            "status": "REJECTED_UNTRUSTED_PREDICTION_TIME",
                            "stamp_s": stamp_value,
                            "prediction_time_quality": (
                                self.prediction_time_quality
                            ),
                            "prediction_lidar_odom_delta_s": (
                                self.prediction_time_delta_s
                            ),
                            "time_rejections": self.time_rejections,
                        }
                    )
                )
            )
            return
        if not self.initialized:
            estimated = predicted
            rmse = None
            correspondences = 0
            history = []
            self.initialized = True
        else:
            estimated, rmse, correspondences, history = self.icp(
                source, predicted
            )
            transformed = (
                estimated[:3, :3] @ source.T
            ).T + estimated[:3, 3]
            distances, _ = self.map_tree.query(transformed, k=1)
            self.last_icp_quality = assess_registration_quality(
                transformed,
                self.map_points,
                distances,
                float(
                    self.get_parameter(
                        "icp_max_correspondence_m"
                    ).value
                ),
                int(self.get_parameter("icp_min_points").value),
                float(
                    self.get_parameter("icp_min_inlier_ratio").value
                ),
                float(
                    self.get_parameter(
                        "icp_min_planar_condition_ratio"
                    ).value
                ),
                float(
                    self.get_parameter(
                        "icp_min_normal_observability_ratio"
                    ).value
                ),
            )
            if (
                rmse is None
                or correspondences
                < int(self.get_parameter("icp_min_points").value)
                or self.last_icp_quality["status"] != "ACCEPTED"
            ):
                self.rejected += 1
                estimated = predicted
            if bool(self.get_parameter("constrain_planar").value):
                current_yaw = math.atan2(
                    estimated[1, 0], estimated[0, 0]
                )
                cos_yaw = math.cos(current_yaw)
                sin_yaw = math.sin(current_yaw)
                estimated[:3, :3] = np.array(
                    [
                        [cos_yaw, -sin_yaw, 0.0],
                        [sin_yaw, cos_yaw, 0.0],
                        [0.0, 0.0, 1.0],
                    ]
                )
                estimated[2, 3] = predicted[2, 3]
            correction = inverse_transform(predicted) @ estimated
            correction_translation = float(
                np.linalg.norm(correction[:3, 3])
            )
            correction_rotation = float(
                np.linalg.norm(
                    Rotation.from_matrix(
                        correction[:3, :3]
                    ).as_rotvec()
                )
            )
            self.last_icp_correction = {
                "translation_m": correction_translation,
                "rotation_rad": correction_rotation,
                "accepted": (
                    correction_translation <= 0.25
                    and correction_rotation <= 0.20
                ),
            }
            if not self.last_icp_correction["accepted"]:
                self.icp_rejections += 1
                estimated = predicted
        icp_done = time.monotonic()
        if self.prediction_odom_matrix is None:
            self.time_rejections += 1
            return
        self.map_to_odom = blend_map_to_odom(
            self.map_to_odom,
            estimated,
            self.prediction_odom_matrix,
            float(self.get_parameter("icp_correction_trust").value),
            float(
                self.get_parameter(
                    "max_accumulated_translation_m"
                ).value
            ),
            float(
                self.get_parameter("max_accumulated_rotation_rad").value
            ),
        )
        self.pose = self.map_to_odom @ self.prediction_odom_matrix
        current_pose = self.pose.copy()
        origin_base, origin_quality = self.lidar_origin_in_base(stamp_value)
        self.register_keyframe(
            stamp_value,
            source,
            sensor_origin_base=origin_base,
            origin_quality=origin_quality,
        )
        keyframe_done = time.monotonic()
        backend_ms = self._last_backend_ms
        self._last_backend_ms = 0.0
        world_points = (
            self.pose[:3, :3] @ source.T
        ).T + self.pose[:3, 3]
        self.update_map(world_points)
        map_done = time.monotonic()
        if origin_base is not None:
            sensor_origin_world = sensor_origin_in_map(
                current_pose, origin_base
            )
            self.integrate_occupancy(world_points, sensor_origin_world)
        else:
            self.occupancy_origin_missing_frames += 1
        occupancy_done = time.monotonic()
        self.frames += 1
        self.publish_map(cloud.header.stamp)
        self.publish_odometry(cloud.header.stamp, source)
        publish_done = time.monotonic()
        elapsed_ms = (publish_done - started) * 1000.0
        if self._profile_writer is not None:
            self._profile_writer.writerow(
                {
                    "wall_s": started,
                    "stamp_s": stamp_value,
                    "callback_gap_s": callback_gap,
                    "preprocess_ms": (preprocess_done - started) * 1000.0,
                    "predict_ms": (predict_done - preprocess_done) * 1000.0,
                    "icp_ms": (icp_done - predict_done) * 1000.0,
                    "keyframe_ms": (
                        keyframe_done - icp_done
                    ) * 1000.0,
                    "backend_ms": backend_ms,
                    "map_update_ms": (map_done - keyframe_done) * 1000.0,
                    "occupancy_ms": (
                        occupancy_done - map_done
                    ) * 1000.0,
                    "publish_ms": (
                        publish_done - occupancy_done
                    ) * 1000.0,
                    "total_ms": elapsed_ms,
                    "scan_points": int(len(source)),
                    "keyframes": len(self.keyframes),
                    "pose_graph_edges": len(self.pose_graph_edges),
                }
            )
            self._profile_stream.flush()
        status = {
            "status": "OK" if self.frames > 1 else "INITIALIZED",
            "frames": self.frames,
            "rejected_frames": self.rejected,
            "icp_rejections": self.icp_rejections,
            "last_icp_correction": self.last_icp_correction,
            "stamp_s": stamp_value,
            "scan_points": int(len(source)),
            "map_points": int(len(self.map_points)),
            "correspondences": int(correspondences),
            "icp_rmse_m": rmse,
            "processing_ms": elapsed_ms,
            "keyframes": len(self.keyframes),
            "loop_candidates": len(self.loop_candidates),
            "loop_closures": len(self.loop_closures),
            "pose_graph_edges": len(self.pose_graph_edges),
            "pose_graph_optimizations": len(self.pose_graph_history),
            "last_pose_graph_optimization": (
                self.pose_graph_history[-1]
                if self.pose_graph_history
                else None
            ),
            "occupancy_observed_cells": (
                int(self.occupancy_observed.sum())
                if self.occupancy_observed is not None
                else 0
            ),
            "occupancy_origin_quality": origin_quality,
            "occupancy_origin_missing_frames": (
                self.occupancy_origin_missing_frames
            ),
            "last_loop": (
                self.loop_candidates[-1] if self.loop_candidates else None
            ),
            "pose": self.pose.tolist(),
            "point_timing": "FRAME_LEVEL_ONLY",
            "deskew": "NOT_APPLIED_NO_POINT_TIMESTAMPS",
            "algorithm": "FRAME_LEVEL_LIDAR_ICP_WITH_IMU_WHEEL_PREDICTION",
            "planar_constraint": bool(
                self.get_parameter("constrain_planar").value
            ),
            "imu_yaw_rad": self.imu_yaw,
            "imu_stamp_s": self.imu_stamp,
            "imu_yaw_weight": float(
                self.get_parameter("imu_yaw_weight").value
            ),
            "prediction_time_quality": self.prediction_time_quality,
            "prediction_lidar_odom_delta_s": self.prediction_time_delta_s,
            "odom_backward_count": self.odom_backward_count,
            "odom_duplicate_count": self.odom_duplicate_count,
            "icp_history": history,
            "icp_quality": self.last_icp_quality,
            "time_rejections": self.time_rejections,
        }
        self.status_publisher.publish(String(data=json.dumps(status)))
        self.diagnostics_publisher.publish(
            String(
                data=json.dumps(
                    {
                        "map_to_odom": self.map_to_odom.tolist(),
                        "latest_odom_stamp_s": self.latest_odom_stamp,
                        "scan_stamp_s": stamp_value,
                        "loop_candidates": self.loop_candidates,
                        "loop_closures": self.loop_closures,
                    }
                )
            )
        )

    def publish_map(self, stamp_value):
        map_frame = self.get_parameter("map_frame").value
        self.map_publisher.publish(
            make_cloud(map_frame, stamp_value, self.map_points)
        )
        if self.pose is not None and len(self.map_points):
            center = self.pose[:3, 3]
            local = self.map_points[
                np.linalg.norm(self.map_points[:, :2] - center[:2], axis=1)
                < 4.0
            ]
        else:
            local = self.map_points
        self.local_map_publisher.publish(
            make_cloud(map_frame, stamp_value, local)
        )
        if self.keyframes:
            keyframe_points = np.asarray(
                [row["position"] for row in self.keyframes], dtype=float
            )
            self.keyframe_publisher.publish(
                make_cloud(map_frame, stamp_value, keyframe_points)
            )

    def publish_odometry(self, stamp_value, source):
        map_frame = self.get_parameter("map_frame").value
        odom_frame = self.get_parameter("odom_frame").value
        base_frame = self.get_parameter("base_frame").value
        message = Odometry()
        message.header.stamp = stamp_value
        message.header.frame_id = map_frame
        message.child_frame_id = base_frame
        message.pose.pose.position.x = float(self.pose[0, 3])
        message.pose.pose.position.y = float(self.pose[1, 3])
        message.pose.pose.position.z = float(self.pose[2, 3])
        q = quaternion_from_matrix(self.pose)
        message.pose.pose.orientation.x = float(q[0])
        message.pose.pose.orientation.y = float(q[1])
        message.pose.pose.orientation.z = float(q[2])
        message.pose.pose.orientation.w = float(q[3])
        for index in range(6):
            message.pose.covariance[index * 6 + index] = 0.02
            message.twist.covariance[index * 6 + index] = 0.05
        self.odom_publisher.publish(message)
        pose_stamped = message.pose
        from geometry_msgs.msg import PoseStamped

        stamped = PoseStamped()
        stamped.header = message.header
        stamped.pose = pose_stamped.pose
        self.path.header.stamp = stamp_value
        self.path.poses.append(stamped)
        self.path.poses = self.path.poses[-5000:]
        self.path_publisher.publish(self.path)
        self.publish_transform(map_frame, odom_frame, self.map_to_odom, stamp_value)
        if self.latest_odom_matrix is not None:
            self.publish_transform(
                odom_frame,
                base_frame,
                self.latest_odom_matrix,
                stamp_value,
            )
        self.publish_occupancy(stamp_value)

    def publish_transform(self, parent, child, matrix, stamp_value):
        message = TransformStamped()
        message.header.stamp = stamp_value
        message.header.frame_id = parent
        message.child_frame_id = child
        message.transform.translation.x = float(matrix[0, 3])
        message.transform.translation.y = float(matrix[1, 3])
        message.transform.translation.z = float(matrix[2, 3])
        q = quaternion_from_matrix(matrix)
        message.transform.rotation.x = float(q[0])
        message.transform.rotation.y = float(q[1])
        message.transform.rotation.z = float(q[2])
        message.transform.rotation.w = float(q[3])
        self.tf_broadcaster.sendTransform(message)

    def publish_occupancy(self, stamp_value, force=False):
        if self.occupancy_log_odds is None:
            return
        now = time.monotonic()
        if (
            not force
            and hasattr(self, "_last_occupancy_wall")
            and now - self._last_occupancy_wall < 1.0
        ):
            return
        self._last_occupancy_wall = now
        minimum, resolution, width, height = self.occupancy_arrays()
        occupied_threshold = float(
            self.get_parameter("occupancy_occupied_threshold").value
        )
        free_threshold = float(
            self.get_parameter("occupancy_free_threshold").value
        )
        grid = np.full((height, width), -1, dtype=np.int8)
        observed = self.occupancy_observed
        values = self.occupancy_log_odds
        grid[observed & (values <= free_threshold)] = 0
        grid[observed & (values >= occupied_threshold)] = 100
        message = OccupancyGrid()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = self.get_parameter("map_frame").value
        message.info.resolution = resolution
        message.info.width = int(width)
        message.info.height = int(height)
        message.info.origin.position.x = float(minimum[0])
        message.info.origin.position.y = float(minimum[1])
        message.info.origin.orientation.w = 1.0
        message.data = grid.reshape(-1).tolist()
        self.occupancy_publisher.publish(message)
        probability = 1.0 / (1.0 + np.exp(-values))
        self._last_occupancy = (
            grid,
            probability.astype(np.float32),
            minimum,
            resolution,
        )

    def save_map(self, _request, response):
        target_directory = Path(
            self.get_parameter("map_directory").value
        ).resolve()
        formal_directory = Path(
            self.get_parameter("formal_map_directory").value
        ).resolve()
        if not formal_map_write_allowed(
            target_directory,
            formal_directory,
            bool(
                self.get_parameter("allow_formal_map_overwrite").value
            ),
        ):
            response.success = False
            response.message = (
                "refused formal-map overwrite; configure a candidate "
                "map_directory and use a reviewed promotion"
            )
            return response
        existing_keyframe_file = (
            target_directory / "keyframes/keyframes.json"
        )
        existing_keyframe_count = 0
        if existing_keyframe_file.is_file():
            try:
                existing_keyframe_count = len(
                    json.loads(
                        existing_keyframe_file.read_text(encoding="utf-8")
                    )
                )
            except (OSError, ValueError, TypeError):
                existing_keyframe_count = 0
        minimum_overwrite = int(
            self.get_parameter("minimum_overwrite_keyframes").value
        )
        if (
            existing_keyframe_count > len(self.keyframes)
            and len(self.keyframes) < minimum_overwrite
        ):
            response.success = False
            response.message = (
                "refused to overwrite "
                f"{existing_keyframe_count} historical keyframes with "
                f"{len(self.keyframes)} live keyframes"
            )
            return response
        target_directory.parent.mkdir(parents=True, exist_ok=True)
        directory = target_directory.parent / (
            f".{target_directory.name}.staging-{time.time_ns()}"
        )
        # A saved map is one complete generation. Copying the old directory
        # would carry superseded files into the next manifest and could mix
        # generations. The atomic exchange below preserves the old generation
        # until the new complete directory is ready.
        directory.mkdir(parents=True, exist_ok=False)
        if self.keyframes and self.keyframe_scans:
            if self._pose_graph_dirty:
                self.optimize_pose_graph("map_save")
                self._pose_graph_dirty = False
            # Persist a deterministic reconstruction from keyframe history,
            # rather than a mixture of old keyframes and uncommitted live
            # scans present only in the current process.
            self.rebuild_map_from_keyframes()
            self.publish_occupancy(
                self.get_clock().now().nanoseconds * 1.0e-9,
                force=True,
            )
        if len(self.map_points) == 0:
            shutil.rmtree(directory, ignore_errors=True)
            response.success = False
            response.message = "map is empty"
            return response
        np.save(directory / "global_map.npy", self.map_points)
        with (directory / "global_map.pcd").open("w", encoding="utf-8") as stream:
            stream.write("# .PCD v0.7\nVERSION 0.7\nFIELDS x y z\n")
            stream.write("SIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n")
            stream.write(f"WIDTH {len(self.map_points)}\nHEIGHT 1\n")
            stream.write("VIEWPOINT 0 0 0 1 0 0 0\n")
            stream.write(f"POINTS {len(self.map_points)}\nDATA ascii\n")
            for point in self.map_points:
                stream.write(
                    f"{point[0]:.6f} {point[1]:.6f} {point[2]:.6f}\n"
                )
        with (directory / "global_map.ply").open("w", encoding="utf-8") as stream:
            stream.write("ply\nformat ascii 1.0\n")
            stream.write(f"element vertex {len(self.map_points)}\n")
            stream.write("property float x\nproperty float y\nproperty float z\nend_header\n")
            for point in self.map_points:
                stream.write(
                    f"{point[0]:.6f} {point[1]:.6f} {point[2]:.6f}\n"
                )
        if hasattr(self, "_last_occupancy"):
            grid, probability, minimum, resolution = self._last_occupancy
            pixels = np.full(grid.shape, 205, dtype=np.uint8)
            pixels[grid == 100] = 0
            pixels[grid == 0] = 254
            pgm = directory / "map.pgm"
            with pgm.open("wb") as stream:
                stream.write(f"P5\n{grid.shape[1]} {grid.shape[0]}\n255\n".encode())
                stream.write(np.flipud(pixels).tobytes())
            (directory / "map.yaml").write_text(
                "image: map.pgm\n"
                f"resolution: {resolution}\n"
                f"origin: [{minimum[0]}, {minimum[1]}, 0.0]\n"
                "negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n"
                "note: log-odds sensor-ray occupancy; unknown remains -1\n",
                encoding="utf-8",
            )
            np.save(directory / "occupancy_probability.npy", probability)
        keyframe_dir = directory / "keyframes"
        keyframe_dir.mkdir(exist_ok=True)
        (keyframe_dir / "keyframes.json").write_text(
            json.dumps(self.keyframes, indent=2) + "\n", encoding="utf-8"
        )
        if self.keyframe_scans:
            concatenated = np.concatenate(
                [
                    np.asarray(scan, dtype=np.float32).reshape(-1, 3)
                    for scan in self.keyframe_scans
                ],
                axis=0,
            )
            offsets = np.concatenate(
                (
                    np.asarray([0], dtype=np.int64),
                    np.cumsum(
                        [
                            len(scan)
                            for scan in self.keyframe_scans
                        ],
                        dtype=np.int64,
                    ),
                )
            )
            np.savez_compressed(
                keyframe_dir / "keyframe_scans_v2.npz",
                points=concatenated,
                offsets=offsets,
            )
        (directory / "pose_graph.json").write_text(
            json.dumps(
                {
                    "edges": self.pose_graph_edges,
                    "optimizations": self.pose_graph_history,
                    "poses": [row["pose"] for row in self.keyframes],
                },
                indent=2,
            )
            + "\n",
            encoding="utf-8",
        )
        metadata = {
            "algorithm": "frame_level_lidar_icp_imu_wheel_prediction",
            "coordinate_frame": "map",
            "voxel_size_m": float(self.get_parameter("map_voxel_size_m").value),
            "point_count": int(len(self.map_points)),
            "keyframe_count": len(self.keyframes),
            "loop_candidates": self.loop_candidates,
            "loop_closures": self.loop_closures,
            "loop_closure_method": "REAL_SCAN_TO_KEYFRAME_ICP",
            "pose_graph_optimization": bool(self.pose_graph_history),
            "pose_graph_edges": self.pose_graph_edges,
            "pose_graph_optimization_history": self.pose_graph_history,
            "ground_truth_used_for_loop_closure": False,
            "saved_utc": datetime.now(timezone.utc).isoformat(),
            "calibration_version": "V014.2 OpenCalib + authored sim truth comparison",
            "occupancy_semantics": (
                "log-odds sensor-ray integration; FREE=0, OCCUPIED=100, "
                "UNKNOWN=-1"
            ),
            "occupancy_resolution_m": float(
                self.get_parameter("occupancy_resolution_m").value
            ),
            "occupancy_height_range_m": [
                float(
                    self.get_parameter("occupancy_min_height_m").value
                ),
                float(
                    self.get_parameter("occupancy_max_height_m").value
                ),
            ],
            "occupancy_occupied_threshold_log_odds": float(
                self.get_parameter("occupancy_occupied_threshold").value
            ),
            "occupancy_free_threshold_log_odds": float(
                self.get_parameter("occupancy_free_threshold").value
            ),
            "occupancy_origin_semantics": (
                "LiDAR measurement origin transformed from base_link at "
                "the keyframe acquisition timestamp"
            ),
            "occupancy_origin_legacy_keyframes": int(
                self.occupancy_origin_legacy_keyframes
            ),
        }
        (directory / "map_metadata.yaml").write_text(
            json.dumps(metadata, indent=2) + "\n", encoding="utf-8"
        )
        for stale in (
            directory / "map_manifest.json",
            directory / "map_manifest.json.tmp",
        ):
            stale.unlink(missing_ok=True)
        manifest_rows = []
        for path in sorted(directory.rglob("*")):
            if path.is_file():
                manifest_rows.append(
                    {
                        "path": str(path.relative_to(directory)),
                        "size_bytes": path.stat().st_size,
                        "sha256": sha256_file(path),
                    }
                )
        manifest_path = directory / "map_manifest.json.tmp"
        manifest_path.write_text(
            json.dumps(
                {
                    "schema": "TAIHE-SENTRY-MAP-MANIFEST-002",
                    "created_at": datetime.now(timezone.utc).isoformat(),
                    "complete_file_set": True,
                    "files": manifest_rows,
                },
                indent=2,
            )
            + "\n",
            encoding="utf-8",
        )
        os.replace(manifest_path, directory / "map_manifest.json")
        promote_staged_directory(directory, target_directory)
        response.success = True
        response.message = str(target_directory)
        return response

    def load_map(self, _request, response):
        directory = Path(self.get_parameter("map_directory").value)
        verified = verify_map_manifest(directory)
        if verified["status"] != "PASS":
            response.success = False
            response.message = (
                "map manifest is not loadable; "
                f"status={verified['status']} "
                f"missing={verified['missing']} "
                f"hash_mismatches={verified['hash_mismatches']} "
                f"size_mismatches={verified['size_mismatches']} "
                f"unexpected={verified['unexpected']}"
            )
            return response
        # Decode and validate a complete candidate before replacing live state.
        try:
            map_file = directory / "global_map.npy"
            keyframe_file = directory / "keyframes/keyframes.json"
            graph_file = directory / "pose_graph.json"
            scans_file = directory / "keyframes/keyframe_scans_v2.npz"
            if not scans_file.is_file():
                scans_file = directory / "keyframes/keyframe_scans.npz"
            required = (map_file, keyframe_file, graph_file, scans_file)
            missing = [str(path.relative_to(directory)) for path in required
                       if not path.is_file()]
            if missing:
                raise ValueError(f"required map files missing: {missing}")
            map_points = np.load(map_file, allow_pickle=False).astype(np.float64)
            if (map_points.ndim != 2 or map_points.shape[1] != 3
                    or not np.isfinite(map_points).all()):
                raise ValueError("global_map.npy must have finite shape (N, 3)")
            map_tree = cKDTree(map_points)
            keyframes = json.loads(keyframe_file.read_text(encoding="utf-8"))
            try:
                keyframe_scans = load_contiguous_keyframe_scans(scans_file)
            except (OSError, ValueError) as exc:
                if (scans_file.name != "keyframe_scans.npz" or not bool(
                    self.get_parameter("allow_legacy_pickle_keyframes").value
                )):
                    raise ValueError(
                        "unsafe or unsupported keyframe scan format: "
                        f"{exc}; run migrate_keyframe_scans_v2.py"
                    ) from exc
                self.get_logger().warning(
                    f"Controlled legacy pickle load enabled for {scans_file}"
                )
                with np.load(scans_file, allow_pickle=True) as payload:
                    keyframe_scans = [np.asarray(scan, dtype=np.float64)
                                      for scan in payload["scans"]]
            if not isinstance(keyframes, list) or len(keyframes) != len(keyframe_scans):
                raise ValueError("keyframe metadata/scan counts must match")
            if len(map_points) and not any(len(scan) for scan in keyframe_scans):
                raise ValueError("nonempty map requires nonempty keyframe scans")
            for row, scan in zip(keyframes, keyframe_scans, strict=True):
                pose = np.asarray(row["pose"], dtype=np.float64)
                if pose.shape != (4, 4) or not np.isfinite(pose).all():
                    raise ValueError("keyframe pose must be finite shape (4, 4)")
                if scan.ndim != 2 or scan.shape[1] != 3 or not np.isfinite(scan).all():
                    raise ValueError("keyframe scan must be finite shape (N, 3)")
                origin = row.get("sensor_origin_base")
                if origin is not None:
                    origin = np.asarray(origin, dtype=np.float64)
                    if origin.shape != (3,) or not np.isfinite(origin).all():
                        raise ValueError("sensor origin must be finite shape (3,)")
            graph = json.loads(graph_file.read_text(encoding="utf-8"))
            if (not isinstance(graph, dict)
                    or not isinstance(graph.get("edges"), list)
                    or not isinstance(graph.get("optimizations"), list)):
                raise ValueError("pose graph requires edges and optimizations lists")
            for edge in graph["edges"]:
                if not isinstance(edge, dict):
                    raise ValueError("pose graph edge must be an object")
                for endpoint in ("source", "target"):
                    index = edge.get(endpoint)
                    if type(index) is not int or not 0 <= index < len(keyframes):
                        raise ValueError(f"pose graph {endpoint} index out of range")
                if edge.get("type") not in ("odometry", "loop_closure"):
                    raise ValueError("unsupported pose graph edge type")
                measurement = edge["measurement"]
                if measurement is not None:
                    measurement = np.asarray(measurement, dtype=np.float64)
                    if measurement.shape != (3,) or not np.isfinite(measurement).all():
                        raise ValueError("pose graph measurement must be finite shape (3,)")
                weight = float(edge.get("weight", 1.0))
                if not math.isfinite(weight) or weight < 0:
                    raise ValueError("pose graph weight must be finite and nonnegative")
        except (OSError, ValueError, TypeError, KeyError, IndexError) as exc:
            response.success = False
            response.message = f"map candidate rejected: {exc}"
            return response

        # Rebuild uses fresh occupancy arrays. Restore the old object references
        # if a derived product fails, so a failed load cannot mix generations.
        attributes = (
            "map_points", "map_tree", "keyframes", "keyframe_scans", "pose",
            "pose_graph_edges", "pose_graph_history", "occupancy_log_odds",
            "occupancy_observed", "occupancy_origin_legacy_keyframes",
        )
        previous = {name: getattr(self, name) for name in attributes}
        try:
            self.map_points, self.map_tree = map_points, map_tree
            self.keyframes, self.keyframe_scans = keyframes, keyframe_scans
            self.pose_graph_edges = graph["edges"]
            self.pose_graph_history = graph["optimizations"]
            self.pose = (np.asarray(keyframes[-1]["pose"], dtype=np.float64)
                         if keyframes else np.eye(4))
            self.rebuild_map_from_keyframes()
        except Exception as exc:
            for name, value in previous.items():
                setattr(self, name, value)
            response.success = False
            response.message = f"map rebuild failed; previous map retained: {exc}"
            return response
        try:
            self.publish_occupancy(
                self.get_clock().now().nanoseconds * 1.0e-9, force=True,
            )
        except Exception as exc:
            # Publication is external to the committed in-memory generation;
            # it may already have reached subscribers, so do not roll it back.
            response.success = False
            response.message = f"map loaded; occupancy publication failed: {exc}"
            return response
        response.success = True
        response.message = (
            f"loaded {len(self.map_points)} points, "
            f"{len(self.keyframes)} keyframes, "
            f"{len(self.pose_graph_edges)} pose-graph edges; "
            f"rebuilt {int(self.occupancy_observed.sum())} known cells; "
            f"legacy-origin keyframes "
            f"{self.occupancy_origin_legacy_keyframes}"
        )
        return response

    def relocalize(self, _request, response):
        if self.last_scan is None or self.map_tree is None:
            response.success = False
            response.message = "need loaded map and one live scan"
            return response
        initial = np.eye(4)
        estimated, rmse, correspondences, history = self.icp(
            self.last_scan, initial
        )
        if rmse is None or correspondences < int(
            self.get_parameter("icp_min_points").value
        ):
            response.success = False
            response.message = "ICP relocalization rejected"
            return response
        self.pose = estimated
        self.map_to_odom = self.pose @ inverse_transform(
            self.latest_odom_matrix
        )
        response.success = True
        response.message = json.dumps(
            {
                "rmse_m": rmse,
                "correspondences": correspondences,
                "iterations": history,
                "pose": self.pose.tolist(),
            }
        )
        return response

    def destroy_node(self):
        if self._profile_stream is not None:
            self._profile_stream.flush()
            self._profile_stream.close()
            self._profile_stream = None
            self._profile_writer = None
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = SlamNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

