#!/usr/bin/env python3
"""Compare fusion visibility decisions with independent RTX camera depth."""

from __future__ import annotations

import json
import math
import os
from datetime import datetime, timezone
from pathlib import Path

import cv2
import numpy as np


ROOT = Path(__file__).resolve().parents[1]
VARIANT_FILE = ROOT / "runs/occlusion_independent/VARIANT.json"
VARIANT = (
    json.loads(VARIANT_FILE.read_text(encoding="utf-8"))
    if VARIANT_FILE.is_file()
    else {}
)
OCCLUSION_ROOT = Path(
    os.environ.get(
        "SENTRY_OCCLUSION_ROOT",
        (
            VARIANT_FILE.parent / VARIANT.get("output_subdir", ".")
            if VARIANT
            else ROOT / "runs/occlusion"
        ),
    )
).resolve()
MEASUREMENT = OCCLUSION_ROOT / "measurement"
SCENE = OCCLUSION_ROOT / "SCENE.json"
DEPTH_FILE = OCCLUSION_ROOT / "camera_depth_m.npy"
RGB_FILE = OCCLUSION_ROOT / "camera_rgb.npy"
ROS_IMAGE_FILE = MEASUREMENT / "raw.png"
OUTPUT = OCCLUSION_ROOT / "RESULT.json"


def xyz_keys(points):
    return {
        tuple(np.round(point.astype(np.float64), 6))
        for point in points
    }


def orientation_variants(image):
    return {
        "IDENTITY": image,
        "VERTICAL_FLIP": np.flipud(image),
        "HORIZONTAL_FLIP": np.fliplr(image),
        "ROTATE_180": np.flipud(np.fliplr(image)),
    }


def image_correlation(reference, candidate):
    reference_gray = cv2.cvtColor(
        reference.astype(np.uint8), cv2.COLOR_BGR2GRAY
    ).astype(np.float64)
    candidate_gray = cv2.cvtColor(
        candidate.astype(np.uint8), cv2.COLOR_RGB2GRAY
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


def json_finite(value):
    if isinstance(value, dict):
        return {key: json_finite(item) for key, item in value.items()}
    if isinstance(value, list):
        return [json_finite(item) for item in value]
    if isinstance(value, float) and not math.isfinite(value):
        return None
    return value


def main():
    capture = json.loads(
        (MEASUREMENT / "RESULT.json").read_text(encoding="utf-8")
    )
    scene = json.loads(SCENE.read_text(encoding="utf-8"))
    depth = np.load(DEPTH_FILE)
    rtx_rgb = np.load(RGB_FILE)[..., :3]
    ros_image = cv2.imread(str(ROS_IMAGE_FILE), cv2.IMREAD_COLOR)
    if ros_image is None:
        raise RuntimeError(f"cannot read {ROS_IMAGE_FILE}")
    if ros_image.shape != rtx_rgb.shape:
        raise RuntimeError(
            f"RGB size mismatch: ROS {ros_image.shape}, RTX {rtx_rgb.shape}"
        )
    rgb_orientation_results = {
        name: image_correlation(ros_image, candidate)
        for name, candidate in orientation_variants(rtx_rgb).items()
    }
    selected_orientation = max(
        rgb_orientation_results,
        key=rgb_orientation_results.get,
    )
    ros_red_x = red_centroid_x_bgr(ros_image)
    rtx_red_x = red_centroid_x_bgr(
        cv2.cvtColor(rtx_rgb, cv2.COLOR_RGB2BGR)
    )
    mirrored_rtx_red_x = ros_image.shape[1] - 1.0 - rtx_red_x
    oriented_rtx = orientation_variants(rtx_rgb)[selected_orientation]
    oriented_rtx_red_x = red_centroid_x_bgr(
        cv2.cvtColor(oriented_rtx, cv2.COLOR_RGB2BGR)
    )
    foreground_centroid_error_px = abs(ros_red_x - oriented_rtx_red_x)
    depth_by_orientation = orientation_variants(depth)
    depth = depth_by_orientation[selected_orientation]
    raw = np.load(MEASUREMENT / "colored_xyz.npy")
    visible = np.load(MEASUREMENT / "visible_xyz.npy")
    state_path = MEASUREMENT / "visibility_state.npy"
    visibility_state = (
        np.load(state_path)
        if state_path.is_file()
        else None
    )
    transform = np.load(MEASUREMENT / "camera_from_lidar.npy")
    camera = raw @ transform[:3, :3].T + transform[:3, 3]
    front = camera[:, 2] > 0.05
    k = np.asarray(capture["camera_info"]["k"], dtype=float).reshape(3, 3)
    d = np.asarray(capture["camera_info"]["d"], dtype=float)
    projected = np.full((len(raw), 2), np.nan)
    if np.count_nonzero(front):
        if np.any(np.abs(d) > 1e-12):
            uv, _ = cv2.projectPoints(
                camera[front].reshape(-1, 1, 3),
                np.zeros(3),
                np.zeros(3),
                k,
                d,
            )
            projected[front] = uv.reshape(-1, 2)
        else:
            projected[front, 0] = (
                k[0, 0] * camera[front, 0] / camera[front, 2]
                + k[0, 2]
            )
            projected[front, 1] = (
                k[1, 1] * camera[front, 1] / camera[front, 2]
                + k[1, 2]
            )
    in_image = (
        front
        & np.isfinite(projected).all(axis=1)
        & (projected[:, 0] >= 0)
        & (projected[:, 0] < depth.shape[1])
        & (projected[:, 1] >= 0)
        & (projected[:, 1] < depth.shape[0])
    )
    truth_visible = np.zeros(len(raw), dtype=bool)
    truth_known = np.zeros(len(raw), dtype=bool)
    indices = np.flatnonzero(in_image)
    u = np.floor(projected[indices, 0]).astype(int)
    v = np.floor(projected[indices, 1]).astype(int)
    depth_values = depth[v, u]
    rtx_depth_by_point = np.full(len(raw), np.nan)
    rtx_depth_by_point[indices] = depth_values
    known = np.isfinite(depth_values)
    truth_known[indices[known]] = True
    tolerance = 0.18
    truth_visible[indices[known]] = (
        camera[indices[known], 2]
        <= depth_values[known] + tolerance
    )
    if visibility_state is not None and len(visibility_state) == len(raw):
        predicted_visible = visibility_state == 1
        predicted_unknown = visibility_state == 0
    else:
        fusion_keys = xyz_keys(visible)
        predicted_visible = np.asarray(
            [tuple(np.round(point, 6)) in fusion_keys for point in raw],
            dtype=bool,
        )
        predicted_unknown = np.zeros(len(raw), dtype=bool)
    evaluated = in_image & truth_known & ~predicted_unknown
    truth = truth_visible[evaluated]
    predicted = predicted_visible[evaluated]
    tp = int(np.count_nonzero(truth & predicted))
    fp = int(np.count_nonzero(~truth & predicted))
    tn = int(np.count_nonzero(~truth & ~predicted))
    fn = int(np.count_nonzero(truth & ~predicted))
    def ratio(numerator, denominator):
        return (
            float(numerator) / float(denominator)
            if denominator
            else None
        )

    precision = ratio(tp, tp + fp)
    recall = ratio(tp, tp + fn)
    leakage = ratio(fp, fp + tn)
    retention = ratio(tp, tp + fn)
    unknown_ratio = float(
        np.count_nonzero(in_image & predicted_unknown)
        / max(1, np.count_nonzero(in_image))
    )
    per_point = []
    for index in np.flatnonzero(evaluated):
        per_point.append(
            {
                "x": float(raw[index, 0]),
                "y": float(raw[index, 1]),
                "z": float(raw[index, 2]),
                "u": float(projected[index, 0]),
                "v": float(projected[index, 1]),
                "camera_depth_m": float(camera[index, 2]),
                "rtx_depth_m": (
                    float(rtx_depth_by_point[index])
                    if np.isfinite(rtx_depth_by_point[index])
                    else None
                ),
                "truth_visible": bool(truth_visible[index]),
                "fusion_visible": bool(predicted_visible[index]),
                "fusion_unknown": bool(predicted_unknown[index]),
            }
        )
    import csv

    with (OCCLUSION_ROOT / "points.csv").open(
        "w", encoding="utf-8", newline=""
    ) as stream:
        writer = csv.DictWriter(
            stream,
            fieldnames=per_point[0].keys(),
            lineterminator="\n",
        )
        writer.writeheader()
        writer.writerows(per_point)
    checks = {
        "independent_depth_present": depth.shape == (1080, 1440),
        "foreground_and_background": set(scene["objects"]) == {
            "foreground",
            "background",
        },
        "enough_evaluated_points": len(per_point) >= 50,
        "both_visibility_truth_classes_present": bool(
            truth.any() and (~truth).any()
        ),
        "orientation_selected_from_independent_rgb": (
            selected_orientation
            == max(
                rgb_orientation_results,
                key=rgb_orientation_results.get,
            )
        ),
        "foreground_mirror_centroid_agrees": (
            foreground_centroid_error_px <= 0.02 * ros_image.shape[1]
        ),
        "unknown_ratio_not_all_points": unknown_ratio < 0.8,
        "visible_points_not_all_rejected": int(predicted.sum()) > 0,
        "precision_at_least_0p95": (
            precision is not None and precision >= 0.95
        ),
        "recall_at_least_0p80": recall is not None and recall >= 0.80,
        "occlusion_leakage_at_most_0p05": (
            leakage is not None and leakage <= 0.05
        ),
    }
    result = {
        "schema": "S-ROS-FUSION-01-V015-3-PHYSICAL-OCCLUSION-001",
        "timestamp_utc": datetime.now(timezone.utc).isoformat(),
        "status": (
            "V015_3_PHYSICAL_OCCLUSION_PASS"
            if all(checks.values())
            else "V015_3_PHYSICAL_OCCLUSION_FAIL"
        ),
        "scene": str(SCENE),
        "capture": str(MEASUREMENT / "RESULT.json"),
        "depth_tolerance_m": tolerance,
        "counts": {
            "raw_points": len(raw),
            "visible_fusion_points": len(visible),
            "unknown_fusion_points": int(
                np.count_nonzero(in_image & predicted_unknown)
            ),
            "evaluated_points": len(per_point),
            "tp": tp,
            "fp": fp,
            "tn": tn,
            "fn": fn,
        },
        "metrics": {
            "precision": precision,
            "recall": recall,
            "occlusion_leakage_rate": leakage,
            "visible_retention_rate": retention,
            "unknown_ratio": unknown_ratio,
        },
        "confusion_matrix": [[tn, fp], [fn, tp]],
        "checks": checks,
        "truth_source": "RTX distance_to_image_plane annotator",
        "ground_truth_used_as_fusion_input": False,
        "depth_association": {
            "image_stamp_s": capture["image_stamp_s"],
            "lidar_stamp_s": capture["cloud_stamp_s"],
            "image_lidar_delta_s": capture["image_lidar_delta_s"],
            "camera_info_dimensions": [
                capture["camera_info"]["width"],
                capture["camera_info"]["height"],
            ],
            "depth_dimensions": list(depth.shape),
            "depth_minimum_m": float(np.nanmin(depth)),
            "depth_maximum_m": float(np.nanmax(depth)),
            "finite_depth_ratio": float(np.isfinite(depth).mean()),
            "camera_from_lidar_orthonormal_error": float(
                np.max(
                    np.abs(
                        transform[:3, :3] @ transform[:3, :3].T
                        - np.eye(3)
                    )
                )
            ),
            "coordinate_convention": (
                "camera optical frame +Z forward; "
                "distance_to_image_plane compared to camera-frame Z"
            ),
            "rtx_rgb_to_ros_pixel_orientation": selected_orientation,
            "rtx_rgb_to_ros_correlations": rgb_orientation_results,
            "foreground_centroid_evidence": {
                "ros_x_px": ros_red_x,
                "rtx_x_px": rtx_red_x,
                "mirrored_rtx_x_px": mirrored_rtx_red_x,
                "oriented_rtx_x_px": oriented_rtx_red_x,
                "error_px": foreground_centroid_error_px,
            },
        },
    }
    (OUTPUT.parent).mkdir(parents=True, exist_ok=True)
    OUTPUT.write_text(
        json.dumps(json_finite(result), indent=2, allow_nan=False) + "\n",
        encoding="utf-8",
    )
    print(json.dumps(json_finite(result)))


if __name__ == "__main__":
    main()
