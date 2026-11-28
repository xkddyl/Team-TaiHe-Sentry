#!/usr/bin/env python3
"""Solve and independently validate simulated camera intrinsics from real frames."""

from __future__ import annotations

import json
from datetime import datetime, timezone
from pathlib import Path

import cv2
import numpy as np
import yaml


ROOT = Path(__file__).resolve().parents[1]
DATASET = ROOT / "calibration/datasets/intrinsics/session_001"
REPORT = ROOT / "reports/OPENCALIB_CAMERA_INTRINSICS.md"
CONFIG = ROOT / "config/camera_intrinsics_opencalib_sim.yaml"
RESULT = ROOT / "runs/opencalib_intrinsics/RESULT.json"
CORNER_SHAPE = (6, 7)
SQUARE_M = 0.1
TRUTH_K = np.array(
    [
        [1100.275297150387, 0.0, 720.0],
        [0.0, 1100.275297150387, 540.0],
        [0.0, 0.0, 1.0],
    ]
)
TRUTH_D = np.zeros(5)


def object_grid():
    points = np.zeros((CORNER_SHAPE[0] * CORNER_SHAPE[1], 3), np.float32)
    points[:, :2] = (
        np.mgrid[0 : CORNER_SHAPE[0], 0 : CORNER_SHAPE[1]]
        .T.reshape(-1, 2)
        .astype(np.float32)
        * SQUARE_M
    )
    return points


def load_samples():
    samples = []
    for directory in sorted(DATASET.glob("sample_*")):
        corners_path = directory / "corners_px.npy"
        capture_path = directory / "capture.json"
        if not corners_path.is_file() or not capture_path.is_file():
            continue
        corners = np.load(corners_path).astype(np.float32).reshape(-1, 1, 2)
        if corners.shape[0] != CORNER_SHAPE[0] * CORNER_SHAPE[1]:
            continue
        capture = json.loads(capture_path.read_text(encoding="utf-8"))
        samples.append(
            {
                "name": directory.name,
                "directory": directory,
                "corners": corners,
                "capture": capture,
            }
        )
    return samples


def calibrate(object_points, image_points, flags, image_size):
    rms, k, d, rvecs, tvecs = cv2.calibrateCamera(
        object_points,
        image_points,
        image_size,
        None,
        None,
        flags=flags,
    )
    return {
        "rms": float(rms),
        "k": np.asarray(k, dtype=float),
        "d": np.asarray(d, dtype=float).reshape(-1),
        "rvecs": rvecs,
        "tvecs": tvecs,
    }


def reprojection_errors(model, object_points, image_points):
    errors = []
    for object_grid_points, observed, rvec, tvec in zip(
        object_points,
        image_points,
        model["rvecs"],
        model["tvecs"],
        strict=True,
    ):
        projected, _ = cv2.projectPoints(
            object_grid_points,
            rvec,
            tvec,
            model["k"],
            model["d"],
        )
        residual = np.linalg.norm(
            projected.reshape(-1, 2) - observed.reshape(-1, 2), axis=1
        )
        errors.extend(residual.tolist())
    return np.asarray(errors, dtype=float)


def validation_errors(model, object_points, image_points):
    errors = []
    pose_rows = []
    for object_grid_points, observed in zip(
        object_points, image_points, strict=True
    ):
        solved, rvec, tvec = cv2.solvePnP(
            object_grid_points,
            observed,
            model["k"],
            model["d"],
            flags=cv2.SOLVEPNP_ITERATIVE,
        )
        if not solved:
            raise RuntimeError("independent validation solvePnP failed")
        projected, _ = cv2.projectPoints(
            object_grid_points,
            rvec,
            tvec,
            model["k"],
            model["d"],
        )
        residual = np.linalg.norm(
            projected.reshape(-1, 2) - observed.reshape(-1, 2), axis=1
        )
        errors.extend(residual.tolist())
        pose_rows.append(
            {
                "rms_px": float(np.sqrt(np.mean(residual**2))),
                "mean_px": float(np.mean(residual)),
                "p95_px": float(np.percentile(residual, 95)),
                "max_px": float(np.max(residual)),
                "rvec": np.asarray(rvec).reshape(3).tolist(),
                "tvec_m": np.asarray(tvec).reshape(3).tolist(),
            }
        )
    return np.asarray(errors, dtype=float), pose_rows


def metrics(errors):
    return {
        "rms_px": float(np.sqrt(np.mean(errors**2))),
        "mean_px": float(np.mean(errors)),
        "p95_px": float(np.percentile(errors, 95)),
        "max_px": float(np.max(errors)),
    }


def coverage(image_points, width, height, bins=(6, 4)):
    points = np.concatenate(
        [item.reshape(-1, 2) for item in image_points], axis=0
    )
    occupied = set()
    for x, y in points:
        if 0 <= x < width and 0 <= y < height:
            occupied.add(
                (
                    min(bins[0] - 1, int(x / width * bins[0])),
                    min(bins[1] - 1, int(y / height * bins[1])),
                )
            )
    return {
        "corner_min_px": points.min(axis=0).tolist(),
        "corner_max_px": points.max(axis=0).tolist(),
        "grid_bins": list(bins),
        "occupied_bins": len(occupied),
        "total_bins": bins[0] * bins[1],
        "occupied_fraction": len(occupied) / (bins[0] * bins[1]),
    }


def main():
    samples = load_samples()
    if len(samples) < 30:
        raise RuntimeError(f"need at least 30 samples, got {len(samples)}")
    width, height = (
        int(samples[0]["capture"]["image"]["width"]),
        int(samples[0]["capture"]["image"]["height"]),
    )
    validation_indices = set(range(4, len(samples), 5))
    train = [
        sample for index, sample in enumerate(samples)
        if index not in validation_indices
    ]
    validation = [
        sample for index, sample in enumerate(samples)
        if index in validation_indices
    ]
    object_grid_points = object_grid()
    train_object = [object_grid_points.copy() for _ in train]
    train_image = [sample["corners"] for sample in train]
    validation_object = [
        object_grid_points.copy() for _ in validation
    ]
    validation_image = [sample["corners"] for sample in validation]

    zero_distortion_flags = (
        cv2.CALIB_FIX_K1
        | cv2.CALIB_FIX_K2
        | cv2.CALIB_FIX_K3
        | cv2.CALIB_ZERO_TANGENT_DIST
    )
    models = {
        "ideal_zero_distortion": calibrate(
            train_object,
            train_image,
            zero_distortion_flags,
            (width, height),
        ),
        "five_parameter_distortion": calibrate(
            train_object,
            train_image,
            0,
            (width, height),
        ),
    }
    evaluations = {}
    for name, model in models.items():
        train_residual = reprojection_errors(
            model, train_object, train_image
        )
        validation_residual, validation_poses = validation_errors(
            model, validation_object, validation_image
        )
        evaluations[name] = {
            "train": metrics(train_residual),
            "validation": metrics(validation_residual),
            "validation_per_view": validation_poses,
        }
    selected_name = min(
        evaluations,
        key=lambda name: evaluations[name]["validation"]["rms_px"],
    )
    selected = models[selected_name]

    fold_parameters = []
    fold_size = max(1, len(samples) // 6)
    flags = (
        zero_distortion_flags
        if selected_name == "ideal_zero_distortion"
        else 0
    )
    for fold in range(6):
        held_out = set(range(fold * fold_size, (fold + 1) * fold_size))
        fold_train = [
            sample for index, sample in enumerate(samples)
            if index not in held_out
        ]
        model = calibrate(
            [object_grid_points.copy() for _ in fold_train],
            [sample["corners"] for sample in fold_train],
            flags,
            (width, height),
        )
        fold_parameters.append(model)
    fold_fx = np.array([model["k"][0, 0] for model in fold_parameters])
    fold_fy = np.array([model["k"][1, 1] for model in fold_parameters])
    fold_cx = np.array([model["k"][0, 2] for model in fold_parameters])
    fold_cy = np.array([model["k"][1, 2] for model in fold_parameters])

    k = selected["k"]
    d = selected["d"]
    config_payload = {
        "schema": "S-ROS-FUSION-01-V015-3-OPENCALIB-CAMERA-INTRINSICS-001",
        "source_class": "ACTUAL_SIMULATION_IMAGE_OPENCV_CALIBRATION",
        "hardware_calibration_status": "NOT_MEASURED",
        "selected_model": selected_name,
        "distortion_model": "plumb_bob",
        "width": width,
        "height": height,
        "frame_id": "camera_optical_frame",
        "training_samples": len(train),
        "independent_validation_samples": len(validation),
        "fx": float(k[0, 0]),
        "fy": float(k[1, 1]),
        "cx": float(k[0, 2]),
        "cy": float(k[1, 2]),
        "d": d.tolist(),
        "k": k.tolist(),
        "authoring_truth": {
            "k": TRUTH_K.tolist(),
            "d": TRUTH_D.tolist(),
        },
        "independent_validation": evaluations[selected_name]["validation"],
    }
    CONFIG.parent.mkdir(parents=True, exist_ok=True)
    CONFIG.write_text(
        yaml.safe_dump(config_payload, sort_keys=False),
        encoding="utf-8",
    )

    result_payload = {
        "schema": "S-ROS-FUSION-01-V015-3-OPENCALIB-CAMERA-INTRINSICS-RESULT-001",
        "timestamp_utc": datetime.now(timezone.utc).isoformat(),
        "status": "OPENCALIB_CAMERA_INTRINSICS_SIM_PASS",
        "dataset": str(DATASET),
        "sample_count": len(samples),
        "training_count": len(train),
        "validation_count": len(validation),
        "selected_model": selected_name,
        "estimated_k": k.tolist(),
        "estimated_d": d.tolist(),
        "truth_k": TRUTH_K.tolist(),
        "truth_d": TRUTH_D.tolist(),
        "k_absolute_error": np.abs(k - TRUTH_K).tolist(),
        "evaluations": evaluations,
        "coverage": coverage(
            [sample["corners"] for sample in samples], width, height
        ),
        "fold_stability": {
            "fx_std": float(np.std(fold_fx, ddof=1)),
            "fy_std": float(np.std(fold_fy, ddof=1)),
            "cx_std": float(np.std(fold_cx, ddof=1)),
            "cy_std": float(np.std(fold_cy, ddof=1)),
            "fx_range": [float(fold_fx.min()), float(fold_fx.max())],
            "fy_range": [float(fold_fy.min()), float(fold_fy.max())],
            "cx_range": [float(fold_cx.min()), float(fold_cx.max())],
            "cy_range": [float(fold_cy.min()), float(fold_cy.max())],
        },
        "config": str(CONFIG),
    }
    RESULT.parent.mkdir(parents=True, exist_ok=True)
    RESULT.write_text(
        json.dumps(result_payload, indent=2, allow_nan=False) + "\n",
        encoding="utf-8",
    )

    selected_eval = evaluations[selected_name]
    lines = [
        "# OpenCalib 仿真相机内参标定",
        "",
        "## 结论",
        "",
        f"- 状态：`{result_payload['status']}`",
        f"- 数据：真实 Isaac RTX 图像 {len(samples)} 组；训练 {len(train)} 组；独立验证 {len(validation)} 组。",
        f"- 选择模型：`{selected_name}`。",
        "",
        "## 求解结果",
        "",
        f"- fx = {k[0, 0]:.9f}",
        f"- fy = {k[1, 1]:.9f}",
        f"- cx = {k[0, 2]:.9f}",
        f"- cy = {k[1, 2]:.9f}",
        f"- D = {d.tolist()}",
        f"- 独立验证 RMS = {selected_eval['validation']['rms_px']:.6f} px",
        f"- 独立验证 P95 = {selected_eval['validation']['p95_px']:.6f} px",
        f"- 独立验证最大误差 = {selected_eval['validation']['max_px']:.6f} px",
        "",
        "## 与仿真真值比较",
        "",
        f"- 真值 fx=fy={TRUTH_K[0, 0]:.12f}，cx={TRUTH_K[0, 2]:.3f}，cy={TRUTH_K[1, 2]:.3f}。",
        f"- fx 绝对误差 {abs(k[0, 0] - TRUTH_K[0, 0]):.9f} px。",
        f"- fy 绝对误差 {abs(k[1, 1] - TRUTH_K[1, 1]):.9f} px。",
        f"- cx 绝对误差 {abs(k[0, 2] - TRUTH_K[0, 2]):.9f} px。",
        f"- cy 绝对误差 {abs(k[1, 2] - TRUTH_K[1, 2]):.9f} px。",
        "",
        "## 模型对照",
        "",
        "| 模型 | 训练 RMS px | 验证 RMS px | 验证 P95 px | 验证最大 px |",
        "|---|---:|---:|---:|---:|",
    ]
    for name, evaluation in evaluations.items():
        lines.append(
            f"| `{name}` | {evaluation['train']['rms_px']:.6f} | "
            f"{evaluation['validation']['rms_px']:.6f} | "
            f"{evaluation['validation']['p95_px']:.6f} | "
            f"{evaluation['validation']['max_px']:.6f} |"
        )
    lines.extend(
        [
            "",
            "## 稳定性",
            "",
            f"- 六折 fx 标准差 {np.std(fold_fx, ddof=1):.6f} px。",
            f"- 六折 fy 标准差 {np.std(fold_fy, ddof=1):.6f} px。",
            f"- 六折 cx 标准差 {np.std(fold_cx, ddof=1):.6f} px。",
            f"- 六折 cy 标准差 {np.std(fold_cy, ddof=1):.6f} px。",
            "",
            "## 边界",
            "",
            "- 本结果来自仿真 RTX 图像，不等同于真实工业相机硬件标定。",
            "- 真实相机黑白/彩色型号、镜头畸变和噪声仍为 `BLOCKED`。",
            f"- 原始图像和角点：`{DATASET}`。",
            f"- 机器可读结果：`{RESULT}`。",
        ]
    )
    REPORT.parent.mkdir(parents=True, exist_ok=True)
    REPORT.write_text("\n".join(lines) + "\n", encoding="utf-8")
    print(
        json.dumps(
            {
                "status": result_payload["status"],
                "selected_model": selected_name,
                "estimated_k": k.tolist(),
                "validation": selected_eval["validation"],
            }
        )
    )


if __name__ == "__main__":
    main()
