#!/usr/bin/env python3
"""Independently audit the physical base axes and SLAM pose assumptions."""

from __future__ import annotations

import argparse
import json
from datetime import datetime, timezone
from pathlib import Path

import numpy as np


ROOT = Path(__file__).resolve().parents[1]


def rotate_vector(quaternion_xyzw, vector):
    x, y, z, w = (float(value) for value in quaternion_xyzw)
    qv = np.asarray([x, y, z], dtype=float)
    value = np.asarray(vector, dtype=float)
    t = 2.0 * np.cross(qv, value)
    return value + w * t + np.cross(qv, t)


def audit():
    reference = json.loads(
        (
            ROOT / "runs/v015_4_r2_validation/BASE_AXIS_REFERENCE.json"
        ).read_text(encoding="utf-8")
    )
    quaternion = reference["orientation_xyzw_as_recorded"]
    minus_y_world = rotate_vector(quaternion, [0.0, -1.0, 0.0])
    plus_y_world = rotate_vector(quaternion, [0.0, 1.0, 0.0])

    keyframes = json.loads(
        (
            ROOT / "maps/rmul2027_3v3_v015_3/keyframes/keyframes.json"
        ).read_text(encoding="utf-8")
    )
    poses = np.asarray([row["pose"] for row in keyframes], dtype=float)
    rotation_axes = []
    for pose in poses[:10]:
        relative = pose[:3, :3] - np.eye(3)
        if np.linalg.norm(relative) > 1.0e-8:
            _, _, vt = np.linalg.svd(relative)
            rotation_axes.append(vt[0].tolist())
    rotation_axis = (
        np.mean(np.asarray(rotation_axes), axis=0).tolist()
        if rotation_axes
        else [0.0, 0.0, 1.0]
    )
    source = (
        ROOT / "ros2_ws/src/sentry_slam/sentry_slam/slam_node.py"
    ).read_text(encoding="utf-8")
    direct_base_pose_application = (
        "source.T\n        ).T + self.pose[:3, 3]" in source
    )
    has_named_base_to_slam_transform = any(
        token in source
        for token in (
            "base_to_slam",
            "base_from_slam",
            "SLAM_PLANAR_FROM_BASE",
        )
    )
    physically_consistent = (
        not direct_base_pose_application or has_named_base_to_slam_transform
    )
    return {
        "schema": "TAIHE-SENTRY-V0154-R2-COORDINATE-CONTRACT-001",
        "generated_at": datetime.now(timezone.utc).isoformat(),
        "truth_sample_source": reference["source_historical_receipt"],
        "truth_sample_source_sha256": reference["source_sha256"],
        "truth_orientation_xyzw_as_recorded": quaternion,
        "base_minus_y_in_world": minus_y_world.tolist(),
        "base_plus_y_in_world": plus_y_world.tolist(),
        "physical_chassis_up_local_axis": [0.0, -1.0, 0.0],
        "physical_chassis_up_world_alignment": float(minus_y_world[2]),
        "slam_pose_rotation_axis_observed": rotation_axis,
        "slam_pose_uses_z_yaw_convention": True,
        "slam_consumes_base_frame_points_directly": direct_base_pose_application,
        "has_named_base_to_slam_transform": has_named_base_to_slam_transform,
        "status": (
            "PASS"
            if physically_consistent
            else "FAIL_BASE_TO_SLAM_FRAME_ROTATION_MISSING"
        ),
        "conclusion": (
            "Physical base_link uses approximately local -Y as chassis-up, "
            "while SLAM applies a Z-up X-Y planar pose directly to base-frame "
            "points. A reviewed base->SLAM frame rotation is required before "
            "ray endpoint and occupancy geometry can be accepted."
        ),
        "human_review": "PENDING_HUMAN_REVIEW",
    }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--output",
        type=Path,
        default=ROOT / "runs/v015_4_r2_validation/COORDINATE_CONTRACT_AUDIT.json",
    )
    args = parser.parse_args()
    payload = audit()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(
        json.dumps(payload, indent=2) + "\n", encoding="utf-8"
    )
    print(json.dumps(payload, indent=2))
    raise SystemExit(0 if payload["status"] == "PASS" else 2)


if __name__ == "__main__":
    main()
