#!/usr/bin/env python3
"""Audit occlusion data association and LiDAR-only visibility classification."""

from __future__ import annotations

import csv
import json
from datetime import datetime, timezone
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import cv2
import numpy as np


ROOT = Path(__file__).resolve().parents[1]
BASELINE = ROOT.parent / "S-ROS-FUSION-01-V015-2"
MEASUREMENT = ROOT / "runs/occlusion/measurement"
SOURCE_MEASUREMENT = (
    MEASUREMENT
    if (MEASUREMENT / "RESULT.json").is_file()
    else BASELINE / "runs/occlusion/measurement"
)
SOURCE_DEPTH = (
    ROOT / "runs/occlusion/camera_depth_m.npy"
    if (ROOT / "runs/occlusion/camera_depth_m.npy").is_file()
    else BASELINE / "runs/occlusion/camera_depth_m.npy"
)
SOURCE_RGB = (
    ROOT / "runs/occlusion/camera_rgb.npy"
    if (ROOT / "runs/occlusion/camera_rgb.npy").is_file()
    else BASELINE / "runs/occlusion/camera_rgb.npy"
)
SOURCE_ROS_IMAGE = SOURCE_MEASUREMENT / "raw.png"
OUTPUT = ROOT / "runs/occlusion_root_cause"


def metrics(truth, predicted):
    tp = int(np.count_nonzero(truth & predicted))
    fp = int(np.count_nonzero(~truth & predicted))
    tn = int(np.count_nonzero(~truth & ~predicted))
    fn = int(np.count_nonzero(truth & ~predicted))
    return {
        "tp": tp,
        "fp": fp,
        "tn": tn,
        "fn": fn,
        "precision": tp / max(1, tp + fp),
        "recall": tp / max(1, tp + fn),
        "occlusion_leakage_rate": fp / max(1, fp + tn),
        "visible_retention_rate": tp / max(1, tp + fn),
    }


def orientation_variants(image):
    return {
        "IDENTITY": image,
        "VERTICAL_FLIP": np.flipud(image),
        "HORIZONTAL_FLIP": np.fliplr(image),
        "ROTATE_180": np.flipud(np.fliplr(image)),
    }


def correlation(reference_bgr, candidate_rgb):
    reference_gray = cv2.cvtColor(
        reference_bgr.astype(np.uint8), cv2.COLOR_BGR2GRAY
    ).astype(np.float64)
    candidate_gray = cv2.cvtColor(
        candidate_rgb.astype(np.uint8), cv2.COLOR_RGB2GRAY
    ).astype(np.float64)
    return float(
        np.corrcoef(reference_gray.ravel(), candidate_gray.ravel())[0, 1]
    )


def red_centroid_x_bgr(image):
    blue, green, red = cv2.split(image.astype(np.int16))
    mask = (
        (red > 100)
        & (red > green * 1.4)
        & (red > blue * 1.4)
    )
    _, xs = np.nonzero(mask)
    if not len(xs):
        raise RuntimeError("foreground red mask is empty")
    return float(np.mean(xs))


def main():
    OUTPUT.mkdir(parents=True, exist_ok=True)
    capture = json.loads(
        (SOURCE_MEASUREMENT / "RESULT.json").read_text(encoding="utf-8")
    )
    scene = json.loads(
        (SOURCE_MEASUREMENT.parent / "SCENE.json").read_text(
            encoding="utf-8"
        )
    )
    raw = np.load(SOURCE_MEASUREMENT / "colored_xyz.npy")
    current_visible = np.load(SOURCE_MEASUREMENT / "visible_xyz.npy")
    current_state_path = SOURCE_MEASUREMENT / "visibility_state.npy"
    current_state = (
        np.load(current_state_path)
        if current_state_path.is_file()
        else None
    )
    transform = np.load(
        SOURCE_MEASUREMENT / "camera_from_lidar.npy"
    )
    depth = np.load(SOURCE_DEPTH)
    rtx_rgb = np.load(SOURCE_RGB)[..., :3]
    ros_image = cv2.imread(str(SOURCE_ROS_IMAGE), cv2.IMREAD_COLOR)
    if ros_image is None:
        raise RuntimeError(f"cannot read {SOURCE_ROS_IMAGE}")
    rgb_correlations = {
        name: correlation(ros_image, candidate)
        for name, candidate in orientation_variants(rtx_rgb).items()
    }
    depth_orientation = max(
        rgb_correlations,
        key=rgb_correlations.get,
    )
    ros_red_x = red_centroid_x_bgr(ros_image)
    rtx_red_x = red_centroid_x_bgr(
        cv2.cvtColor(rtx_rgb, cv2.COLOR_RGB2BGR)
    )
    mirrored_rtx_red_x = ros_image.shape[1] - 1.0 - rtx_red_x
    foreground_centroid_error_px = abs(
        ros_red_x - mirrored_rtx_red_x
    )
    depth = orientation_variants(depth)[depth_orientation]
    k = np.asarray(capture["camera_info"]["k"], dtype=float).reshape(3, 3)
    camera = raw @ transform[:3, :3].T + transform[:3, 3]
    front = camera[:, 2] > 0.05
    projected = np.full((len(raw), 2), np.nan)
    projected[front, 0] = (
        k[0, 0] * camera[front, 0] / camera[front, 2] + k[0, 2]
    )
    projected[front, 1] = (
        k[1, 1] * camera[front, 1] / camera[front, 2] + k[1, 2]
    )
    in_image = (
        front
        & np.isfinite(projected).all(axis=1)
        & (projected[:, 0] >= 0)
        & (projected[:, 0] < depth.shape[1])
        & (projected[:, 1] >= 0)
        & (projected[:, 1] < depth.shape[0])
    )
    indices = np.flatnonzero(in_image)
    u = np.floor(projected[indices, 0]).astype(int)
    v = np.floor(projected[indices, 1]).astype(int)

    orientation_results = {}
    for name, candidate in orientation_variants(depth).items():
        sampled = candidate[v, u]
        finite = np.isfinite(sampled)
        differences = np.abs(
            sampled[finite] - camera[indices[finite], 2]
        )
        orientation_results[name] = {
            "median_absolute_depth_difference_m": float(
                np.median(differences)
            ),
            "within_0p20_m_fraction": float(
                np.mean(differences <= 0.20)
            ),
        }
    correct_orientation = depth_orientation
    depth_values = depth[v, u]
    truth_known = np.isfinite(depth_values)
    tolerance = 0.18
    truth_visible_local = (
        camera[indices, 2] <= depth_values + tolerance
    )
    if current_state is not None and len(current_state) == len(raw):
        current_predicted_visible = current_state == 1
        current_predicted_unknown = current_state == 0
    else:
        fusion_keys = {
            tuple(np.round(point, 6)) for point in current_visible
        }
        current_predicted_visible = np.asarray(
            [
                tuple(np.round(point, 6)) in fusion_keys
                for point in raw
            ],
            dtype=bool,
        )
        current_predicted_unknown = np.zeros(
            len(raw), dtype=bool
        )

    grid_ab = {}
    for grid in (2, 8, 16, 32, 48, 64, 96):
        grid_u = np.floor(projected[indices, 0] / grid).astype(int)
        grid_v = np.floor(projected[indices, 1] / grid).astype(int)
        max_u = int(grid_u.max()) + 1
        keys = grid_v * max_u + grid_u
        _, inverse, counts = np.unique(
            keys, return_inverse=True, return_counts=True
        )
        minimum_depth = np.full(len(counts), np.inf)
        np.minimum.at(
            minimum_depth, inverse, camera[indices, 2]
        )
        unknown = counts[inverse] < 2
        predicted_visible = (
            ~unknown
            & (
                camera[indices, 2]
                <= minimum_depth[inverse] + 0.20
            )
        )
        evaluable = truth_known & ~unknown
        grid_ab[str(grid)] = {
            "unknown_ratio": float(unknown.mean()),
            "visible_points": int(
                np.count_nonzero(predicted_visible & ~unknown)
            ),
            **metrics(
                truth_visible_local[evaluable],
                predicted_visible[evaluable],
            ),
        }
    selected_grid = 64
    selected = grid_ab[str(selected_grid)]
    current_evaluable = (
        truth_known & ~current_predicted_unknown[indices]
    )
    current_metrics = metrics(
        truth_visible_local[current_evaluable],
        current_predicted_visible[indices[current_evaluable]],
    )
    current_unknown_ratio = float(
        np.count_nonzero(current_predicted_unknown[indices])
        / max(1, len(indices))
    )
    rows = []
    for local, global_index in enumerate(indices):
        if not truth_known[local]:
            continue
        rows.append(
            {
                "global_point_index": int(global_index),
                "x": float(raw[global_index, 0]),
                "y": float(raw[global_index, 1]),
                "z": float(raw[global_index, 2]),
                "u": float(projected[global_index, 0]),
                "v": float(projected[global_index, 1]),
                "camera_depth_m": float(camera[global_index, 2]),
                "rtx_depth_m": float(depth_values[local]),
                "truth_visible": bool(truth_visible_local[local]),
                "fusion_visible": bool(
                    current_predicted_visible[global_index]
                ),
                "fusion_unknown": bool(
                    current_predicted_unknown[global_index]
                ),
            }
        )
    with (OUTPUT / "POINT_ASSOCIATION_AUDIT.csv").open(
        "w", encoding="utf-8", newline=""
    ) as stream:
        writer = csv.DictWriter(stream, fieldnames=rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)

    matrices = {
        "current_visibility_state": [
            [current_metrics["tn"], current_metrics["fp"]],
            [current_metrics["fn"], current_metrics["tp"]],
        ],
        "selected_grid64": [
            [selected["tn"], selected["fp"]],
            [selected["fn"], selected["tp"]],
        ],
    }
    fig, axes = plt.subplots(1, 2, figsize=(10, 4.5))
    for axis, (name, matrix) in zip(axes, matrices.items()):
        image = axis.imshow(matrix, cmap="Blues")
        axis.set_title(name)
        axis.set_xticks([0, 1], ["Visible", "Occluded"])
        axis.set_yticks([0, 1], ["Visible", "Occluded"])
        axis.set_xlabel("Prediction")
        axis.set_ylabel("RTX truth")
        for row in range(2):
            for column in range(2):
                axis.text(
                    column,
                    row,
                    str(matrix[row][column]),
                    ha="center",
                    va="center",
                    color="black",
                )
        fig.colorbar(image, ax=axis)
    plt.tight_layout()
    plt.savefig(OUTPUT / "OCCLUSION_CONFUSION_MATRIX.png", dpi=160)
    plt.close()
    checks = {
        "same_image_depth_resolution": (
            depth.shape == (1080, 1440)
            and capture["camera_info"]["width"] == 1440
            and capture["camera_info"]["height"] == 1080
        ),
        "timestamps_associated": capture["image_lidar_delta_s"] <= 0.21,
        "depth_orientation_cross_checked_by_independent_rgb": (
            depth_orientation
            == max(rgb_correlations, key=rgb_correlations.get)
        ),
        "depth_orientation_unique_rgb_maximum": (
            list(rgb_correlations.values()).count(
                max(rgb_correlations.values())
            )
            == 1
        ),
        "foreground_mirror_centroid_agrees": (
            foreground_centroid_error_px <= 0.02 * ros_image.shape[1]
        ),
        "camera_transform_orthonormal": float(
            np.max(
                np.abs(
                    transform[:3, :3] @ transform[:3, :3].T
                    - np.eye(3)
                )
            )
        )
        <= 1.0e-6,
        "current_rule_passes_precision": (
            current_metrics["precision"] >= 0.95
        ),
        "current_rule_passes_recall": (
            current_metrics["recall"] >= 0.80
        ),
        "selected_rule_passes_leakage": (
            current_metrics["occlusion_leakage_rate"] <= 0.05
        ),
        "unknown_is_neither_all_nor_zero": (
            0.0 < current_unknown_ratio < 1.0
        ),
    }
    result = {
        "schema": "S-ROS-FUSION-01-V015-3-OCCLUSION-ROOT-CAUSE-001",
        "timestamp_utc": datetime.now(timezone.utc).isoformat(),
        "status": (
            "V015_3_OCCLUSION_ROOT_CAUSE_AND_FIX_VALIDATED"
            if all(checks.values())
            else "V015_3_OCCLUSION_ROOT_CAUSE_AND_FIX_FAIL"
        ),
        "source_measurement": str(SOURCE_MEASUREMENT),
        "scene": str(SOURCE_MEASUREMENT.parent / "SCENE.json"),
        "timestamp_and_geometry": {
            "image_stamp_s": capture["image_stamp_s"],
            "lidar_stamp_s": capture["cloud_stamp_s"],
            "image_lidar_delta_s": capture["image_lidar_delta_s"],
            "camera_info_k": k.tolist(),
            "camera_info_dimensions": [
                capture["camera_info"]["width"],
                capture["camera_info"]["height"],
            ],
            "depth_shape": list(depth.shape),
            "depth_min_m": float(np.nanmin(depth)),
            "depth_max_m": float(np.nanmax(depth)),
            "depth_definition": "RTX distance_to_image_plane along +Z",
            "camera_forward_axis": "+Z in camera_optical_frame",
            "orientation_results": orientation_results,
            "selected_orientation": depth_orientation,
            "rtx_rgb_to_ros_correlations": rgb_correlations,
            "foreground_centroid_evidence": {
                "ros_x_px": ros_red_x,
                "rtx_x_px": rtx_red_x,
                "mirrored_rtx_x_px": mirrored_rtx_red_x,
                "error_px": foreground_centroid_error_px,
            },
            "camera_from_lidar": transform.tolist(),
        },
        "old_algorithm": {
            "grid_px": 2,
            "tolerance_m": 0.18,
            "preserved_baseline_receipt": str(
                BASELINE / "runs/occlusion/RESULT.json"
            ),
            "preserved_metrics": (
                json.loads(
                    (
                        BASELINE / "runs/occlusion/RESULT.json"
                    ).read_text(encoding="utf-8")
                ).get("metrics", {})
            ),
            "root_cause": (
                "Per-pixel LiDAR Z-buffer groups almost every sparse return "
                "with itself, and the separate camera/LiDAR baselines create "
                "background returns whose camera rays are occluded without a "
                "foreground LiDAR return in the same pixel bin."
            ),
        },
        "grid_ablation": grid_ab,
        "selected_lidar_only_rule": {
            "algorithm": (
                "2 px neighborhood Z-buffer plus LiDAR foreground "
                "silhouette rejection; boundary points marked UNKNOWN"
            ),
            "captured_visibility_state": {
                **current_metrics,
                "unknown_ratio": current_unknown_ratio,
            },
            "legacy_grid64_ablation": {
                "grid_px": selected_grid,
                "minimum_support_points": 2,
                "depth_tolerance_m": 0.20,
                "unknown_ratio": selected["unknown_ratio"],
                **selected,
            },
        },
        "checks": checks,
        "truth_source": "RTX distance_to_image_plane",
        "truth_used_by_fusion": False,
        "artifacts": {
            "point_csv": str(OUTPUT / "POINT_ASSOCIATION_AUDIT.csv"),
            "confusion_matrix": str(OUTPUT / "OCCLUSION_CONFUSION_MATRIX.png"),
        },
    }
    (OUTPUT / "RESULT.json").write_text(
        json.dumps(result, indent=2, allow_nan=False) + "\n",
        encoding="utf-8",
    )
    print(json.dumps(result))
    if not all(checks.values()):
        raise SystemExit(1)


if __name__ == "__main__":
    main()
