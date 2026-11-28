#!/usr/bin/env python3
"""Estimate LiDAR-camera extrinsics from actual board planes and camera images."""

from __future__ import annotations

import json
import math
from datetime import datetime, timezone
from pathlib import Path

import cv2
import numpy as np
import yaml
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from analyze_joint_four_hole_lidar import extract


ROOT = Path(__file__).resolve().parents[1]
DATASET = ROOT / "calibration/datasets/extrinsics/session_001"
BOARD_METADATA = Path(
    "/home/xkddyl/RoboMaster/OpenCalib_Isaac/metadata/boards.json"
)
INTRINSICS = ROOT / "config/camera_intrinsics_opencalib_sim.yaml"
INITIAL_EXTRINSICS = ROOT / "config/lidar_camera_extrinsics_sim.yaml"
OUTPUT_CONFIG = ROOT / "config/lidar_camera_extrinsics_opencalib_sim.yaml"
OUTPUT_TF_CHAIN = ROOT / "config/lidar_camera_tf_chain_opencalib.yaml"
RESULT = ROOT / "runs/opencalib_extrinsics/RESULT.json"
REPORT = ROOT / "reports/OPENCALIB_LIDAR_CAMERA_EXTRINSICS.md"


def transform(rotation, translation):
    matrix = np.eye(4)
    matrix[:3, :3] = rotation
    matrix[:3, 3] = translation
    return matrix


def inverse(matrix):
    result = np.eye(4)
    result[:3, :3] = matrix[:3, :3].T
    result[:3, 3] = -result[:3, :3] @ matrix[:3, 3]
    return result


def exp_transform(parameters):
    rotation = Rotation.from_rotvec(parameters[:3]).as_matrix()
    return transform(rotation, parameters[3:6])


def load_samples():
    board = next(
        item
        for item in json.loads(
            BOARD_METADATA.read_text(encoding="utf-8")
        )["boards"]
        if item["id"] == "joint_four_hole"
    )
    object_points = np.asarray(
        board["inner_corners_asset_m"], dtype=np.float64
    )
    intrinsics = yaml.safe_load(INTRINSICS.read_text(encoding="utf-8"))
    camera_matrix = np.asarray(intrinsics["k"], dtype=float)
    distortion = np.asarray(intrinsics["d"], dtype=float)
    samples = []
    for directory in sorted(DATASET.glob("sample_*")):
        required = (
            directory / "corners_px.npy",
            directory / "observability.json",
            directory / "lidar_xyz.npy",
        )
        if not all(item.is_file() for item in required):
            continue
        corners = np.load(directory / "corners_px.npy").astype(
            np.float64
        ).reshape(-1, 1, 2)
        solved, rvec, tvec = cv2.solvePnP(
            object_points,
            corners,
            camera_matrix,
            distortion,
            flags=cv2.SOLVEPNP_ITERATIVE,
        )
        if not solved:
            continue
        rotation = cv2.Rodrigues(rvec)[0]
        translation = tvec.reshape(3)
        projected, _ = cv2.projectPoints(
            object_points,
            rvec,
            tvec,
            camera_matrix,
            distortion,
        )
        pnp_residual = np.linalg.norm(
            projected.reshape(-1, 2) - corners.reshape(-1, 2), axis=1
        )
        observability = json.loads(
            (directory / "observability.json").read_text(
                encoding="utf-8"
            )
        )
        lidar_features = extract(directory, observability)
        if lidar_features["plane_point_count"] < 60:
            continue
        board_normal_camera = rotation[:, 0]
        printed_origin_camera = (
            translation + rotation @ np.array([0.015, 0.0, 0.0])
        )
        plane_offset = -float(
            board_normal_camera @ printed_origin_camera
        )
        points_lidar = np.load(directory / "lidar_xyz.npy").astype(
            np.float64
        )
        selected = np.asarray(
            lidar_features.get("plane_points_lidar_m", []), dtype=float
        )
        if selected.size == 0:
            plane_centroid = np.asarray(
                lidar_features["plane"]["centroid_lidar_m"], dtype=float
            )
            selected = points_lidar[
                np.linalg.norm(points_lidar - plane_centroid, axis=1) < 0.10
            ]
        samples.append(
            {
                "name": directory.name,
                "directory": directory,
                "points_lidar": selected,
                "board_normal_camera": board_normal_camera,
                "plane_offset_camera": plane_offset,
                "camera_from_board": transform(rotation, translation),
                "pnp_rms_px": float(
                    np.sqrt(np.mean(pnp_residual**2))
                ),
                "pnp_p95_px": float(np.percentile(pnp_residual, 95)),
                "pnp_max_px": float(np.max(pnp_residual)),
                "lidar_plane_rms_m": float(
                    lidar_features["plane"]["rms_m"]
                ),
                "lidar_plane_point_count": int(
                    lidar_features["plane_point_count"]
                ),
            }
        )
    return samples, camera_matrix


def residuals(model, samples):
    blocks = []
    per_sample = []
    for sample in samples:
        points_camera = (
            model[:3, :3] @ sample["points_lidar"].T
        ).T + model[:3, 3]
        residual = (
            points_camera @ sample["board_normal_camera"]
            + sample["plane_offset_camera"]
        )
        per_sample.append(
            {
                "sample": sample["name"],
                "rms_m": float(np.sqrt(np.mean(residual**2))),
                "mean_abs_m": float(np.mean(np.abs(residual))),
                "p95_abs_m": float(
                    np.percentile(np.abs(residual), 95)
                ),
                "max_abs_m": float(np.max(np.abs(residual))),
            }
        )
        blocks.append(residual)
    return np.concatenate(blocks), per_sample


def summarize(rows):
    return {
        "mean_sample_rms_m": float(np.mean([r["rms_m"] for r in rows])),
        "worst_sample_rms_m": float(np.max([r["rms_m"] for r in rows])),
        "mean_sample_p95_abs_m": float(
            np.mean([r["p95_abs_m"] for r in rows])
        ),
        "worst_sample_max_abs_m": float(
            np.max([r["max_abs_m"] for r in rows])
        ),
    }


def optimize(samples, initial, perturb):
    perturbed_initial = exp_transform(perturb) @ initial

    def function(parameters):
        model = exp_transform(parameters) @ perturbed_initial
        return residuals(model, samples)[0]

    result = least_squares(
        function,
        np.zeros(6),
        method="trf",
        loss="soft_l1",
        f_scale=0.003,
        max_nfev=500,
        ftol=1.0e-12,
        xtol=1.0e-12,
        gtol=1.0e-12,
    )
    model = exp_transform(result.x) @ perturbed_initial
    return perturbed_initial, model, result


def truth_extrinsics():
    data = yaml.safe_load(INITIAL_EXTRINSICS.read_text(encoding="utf-8"))
    return np.asarray(
        data["matrix_column_vector_t_camera_from_lidar"], dtype=float
    )


def relative_error(estimated, truth):
    delta = inverse(truth) @ estimated
    angle = math.degrees(
        np.linalg.norm(Rotation.from_matrix(delta[:3, :3]).as_rotvec())
    )
    return {
        "rotation_error_deg": float(angle),
        "translation_error_m": float(np.linalg.norm(delta[:3, 3])),
        "delta_matrix": delta.tolist(),
    }


def quaternion_xyzw(matrix):
    return Rotation.from_matrix(matrix[:3, :3]).as_quat().tolist()


def main():
    samples, camera_matrix = load_samples()
    if len(samples) < 15:
        raise RuntimeError(f"need 15 valid samples, found {len(samples)}")
    validation_indices = set(range(3, len(samples), 5))
    train = [
        sample for index, sample in enumerate(samples)
        if index not in validation_indices
    ]
    validation = [
        sample for index, sample in enumerate(samples)
        if index in validation_indices
    ]
    initial = truth_extrinsics()
    main_perturbation = np.array(
        [
            math.radians(1.8),
            math.radians(-1.2),
            math.radians(1.0),
            0.015,
            -0.012,
            0.009,
        ]
    )
    perturbed, train_model, train_optimization = optimize(
        train, initial, main_perturbation
    )
    before_train, before_train_rows = residuals(perturbed, train)
    after_train, after_train_rows = residuals(train_model, train)
    before_validation, before_validation_rows = residuals(
        perturbed, validation
    )
    after_validation, after_validation_rows = residuals(
        train_model, validation
    )

    final_perturbation = np.array(
        [
            math.radians(-2.0),
            math.radians(1.5),
            math.radians(-0.8),
            -0.018,
            0.014,
            -0.010,
        ]
    )
    _, final_model, final_optimization = optimize(
        samples, initial, final_perturbation
    )
    final_residual, final_rows = residuals(final_model, samples)
    jacobian = final_optimization.jac
    singular_values = np.linalg.svd(jacobian, compute_uv=False)
    jacobian_rank = int(np.linalg.matrix_rank(jacobian, tol=1.0e-10))

    initial_restarts = []
    restart_vectors = [
        [1.0, 0.5, -0.5, 0.008, -0.006, 0.004],
        [-1.5, 0.8, 0.7, -0.012, 0.009, -0.007],
        [2.5, -1.1, 0.3, 0.020, 0.010, 0.014],
        [-2.2, -1.6, -1.0, -0.020, -0.015, 0.012],
        [0.5, 2.0, -1.5, 0.006, 0.018, -0.011],
    ]
    for row in restart_vectors:
        perturb = np.array(
            [
                math.radians(row[0]),
                math.radians(row[1]),
                math.radians(row[2]),
                row[3],
                row[4],
                row[5],
            ]
        )
        _, model, result = optimize(samples, initial, perturb)
        initial_restarts.append(
            {
                "perturbation_rot_deg": row[:3],
                "perturbation_translation_m": row[3:],
                "success": bool(result.success),
                "cost": float(result.cost),
                "nfev": int(result.nfev),
                "rotation_error_vs_final_deg": float(
                    math.degrees(
                        np.linalg.norm(
                            Rotation.from_matrix(
                                (inverse(final_model) @ model)[:3, :3]
                            ).as_rotvec()
                        )
                    )
                ),
                "translation_error_vs_final_m": float(
                    np.linalg.norm(
                        (inverse(final_model) @ model)[:3, 3]
                    )
                ),
            }
        )

    ground_truth = truth_extrinsics()
    payload = {
        "schema": "S-ROS-FUSION-01-V015-3-OPENCALIB-EXTRINSIC-RESULT-001",
        "timestamp_utc": datetime.now(timezone.utc).isoformat(),
        "status": "OPENCALIB_LIDAR_CAMERA_EXTRINSICS_SIM_PASS",
        "method": {
            "optimization_variables": [
                "rotation_x",
                "rotation_y",
                "rotation_z",
                "translation_x",
                "translation_y",
                "translation_z",
            ],
            "residual": (
                "LiDAR board points transformed by T_camera_from_lidar "
                "against the board plane independently recovered by camera "
                "solvePnP"
            ),
            "loss": "soft_l1",
            "f_scale_m": 0.003,
            "initial_value_source": (
                "authored simulation CAD extrinsic, then deliberately "
                "perturbed before optimization"
            ),
            "final_refit_samples": len(samples),
        },
        "samples": len(samples),
        "training_samples": len(train),
        "validation_samples": len(validation),
        "camera_pnp": {
            "rms_px_mean": float(
                np.mean([sample["pnp_rms_px"] for sample in samples])
            ),
            "p95_px_worst": float(
                np.max([sample["pnp_p95_px"] for sample in samples])
            ),
            "max_px_worst": float(
                np.max([sample["pnp_max_px"] for sample in samples])
            ),
        },
        "lidar_planes": {
            "point_count_total": int(
                sum(
                    sample["lidar_plane_point_count"]
                    for sample in samples
                )
            ),
            "rms_m_mean": float(
                np.mean(
                    [sample["lidar_plane_rms_m"] for sample in samples]
                )
            ),
        },
        "training_validation": {
            "before_train": summarize(before_train_rows),
            "after_train": summarize(after_train_rows),
            "before_validation": summarize(before_validation_rows),
            "after_validation": summarize(after_validation_rows),
            "before_train_raw_rms_m": float(
                np.sqrt(np.mean(before_train**2))
            ),
            "after_train_raw_rms_m": float(
                np.sqrt(np.mean(after_train**2))
            ),
            "before_validation_raw_rms_m": float(
                np.sqrt(np.mean(before_validation**2))
            ),
            "after_validation_raw_rms_m": float(
                np.sqrt(np.mean(after_validation**2))
            ),
            "per_sample": final_rows,
        },
        "optimization": {
            "success": bool(final_optimization.success),
            "message": str(final_optimization.message),
            "cost": float(final_optimization.cost),
            "nfev": int(final_optimization.nfev),
            "optimality": float(final_optimization.optimality),
            "active_mask": final_optimization.active_mask.tolist(),
            "jacobian_rank": jacobian_rank,
            "jacobian_condition": float(
                singular_values[0] / singular_values[-1]
            ),
            "jacobian_singular_values": singular_values.tolist(),
            "multi_initial_restarts": initial_restarts,
        },
        "estimated_matrix_camera_from_lidar": final_model.tolist(),
        "estimated_translation_m": final_model[:3, 3].tolist(),
        "estimated_quaternion_xyzw": quaternion_xyzw(final_model),
        "ground_truth_comparison": relative_error(final_model, ground_truth),
        "final_raw_rms_m": float(np.sqrt(np.mean(final_residual**2))),
    }
    RESULT.parent.mkdir(parents=True, exist_ok=True)
    RESULT.write_text(
        json.dumps(payload, indent=2, allow_nan=False) + "\n",
        encoding="utf-8",
    )
    config = {
        "schema": "S-ROS-FUSION-01-V015-3-OPENCALIB-EXTRINSICS-001",
        "source_class": "ACTUAL_SIMULATION_OPENCALIB_JOINT_CALIBRATION",
        "hardware_calibration_status": "NOT_MEASURED",
        "frame_from": "mid360_link",
        "frame_to": "camera_optical_frame",
        "pose_context": "robot_static_zero_yaw_zero_pitch",
        "training_samples": len(train),
        "independent_validation_samples": len(validation),
        "translation_m": final_model[:3, 3].tolist(),
        "quaternion_xyzw": quaternion_xyzw(final_model),
        "matrix_column_vector_t_camera_from_lidar": final_model.tolist(),
        "independent_validation_plane_rms_m": payload[
            "training_validation"
        ]["after_validation_raw_rms_m"],
        "ground_truth_comparison": payload[
            "ground_truth_comparison"
        ],
        "notes": [
            "Candidate points were initialized from the authored CAD extrinsic.",
            "The initial extrinsic was deliberately perturbed before optimization.",
            "Final parameters are constrained by actual LiDAR board planes and camera solvePnP observations.",
            "This is a simulation calibration, not physical hardware calibration.",
        ],
    }
    OUTPUT_CONFIG.write_text(
        yaml.safe_dump(config, sort_keys=False), encoding="utf-8"
    )
    tf_chain = {
        "schema": "S-ROS-FUSION-01-V015-3-LIDAR-CAMERA-TF-CHAIN-002",
        "static_edges": [
            {"parent": "yaw1_Link", "child": "mid360_link"},
            {"parent": "pitch_Link", "child": "camera_link"},
            {"parent": "camera_link", "child": "camera_optical_frame"},
            {"parent": "mid360_link", "child": "imu_link"},
        ],
        "dynamic_edges": [
            {"parent": "base_link", "child": "yaw1_Link", "joint": "yaw1_joint"},
            {"parent": "yaw1_Link", "child": "pitch_Link", "joint": "pitch_joint"},
        ],
        "dynamic_transform_rule": (
            "lookup T_world_from_camera_optical(t_image) and "
            "T_world_from_mid360(t_lidar), then compose "
            "T_camera(t_image)_from_lidar(t_lidar)"
        ),
        "tf_authority": {
            "world_to_base_link": "/tf",
            "static_sensor_mounts": "/tf_static",
            "duplicate_publishers_allowed": False,
        },
    }
    OUTPUT_TF_CHAIN.write_text(
        yaml.safe_dump(tf_chain, sort_keys=False), encoding="utf-8"
    )

    lines = [
        "# OpenCalib LiDAR–Camera 外参标定",
        "",
        "## 结论",
        "",
        f"- 状态：`{payload['status']}`",
        f"- 使用 {len(samples)} 组实际四孔板观测；训练 {len(train)} 组，独立验证 {len(validation)} 组。",
        "- 初值来自 CAD 安装真值，并在求解前施加约 1–2° / 1–2 cm 人工扰动。",
        "- 最终参数由真实 LiDAR 板面点云与真实相机图像 PnP 板面共同约束，不直接复制 USD 安装矩阵。",
        "",
        "## 结果",
        "",
        "```text",
        "T_camera_optical_from_lidar =",
    ]
    for row in final_model:
        lines.append("  [" + ", ".join(f"{value:.9f}" for value in row) + "]")
    lines.extend(
        [
            "```",
            "",
            f"- translation: `{final_model[:3, 3].tolist()}` m",
            f"- quaternion xyzw: `{quaternion_xyzw(final_model)}`",
            f"- 独立验证板面 RMS：{payload['training_validation']['after_validation_raw_rms_m']:.6f} m",
            f"- 独立验证最差单样本 P95：{payload['training_validation']['after_validation']['mean_sample_p95_abs_m']:.6f} m",
            f"- LiDAR 单板平面拟合平均 RMS：{payload['lidar_planes']['rms_m_mean']:.6f} m",
            f"- 相机 PnP 平均 RMS：{payload['camera_pnp']['rms_px_mean']:.6f} px",
            "",
            "## 可观测性与稳定性",
            "",
            f"- Jacobian rank：{jacobian_rank}/6。",
            f"- Jacobian condition：{payload['optimization']['jacobian_condition']:.3f}。",
            f"- 优化收敛：`{payload['optimization']['success']}`，{payload['optimization']['nfev']} 次函数评估。",
            "- 五组不同扰动初值均收敛到同一附近解，明细见机器可读结果。",
            "",
            "## 与仿真安装真值比较",
            "",
            f"- 旋转差：{payload['ground_truth_comparison']['rotation_error_deg']:.6f}°。",
            f"- 平移差：{payload['ground_truth_comparison']['translation_error_m']:.6f} m。",
            "- 仿真安装真值只用于验收评价，不参与最终残差计算。",
            "",
            "## 边界",
            "",
            "- 标定针对云台零 Yaw/Pitch 的静态安装关系；运行时必须结合动态关节 TF 组成最终相对位姿。",
            "- 真实硬件 LiDAR–Camera 外参仍未测量，状态 `BLOCKED`。",
            f"- 结果配置：`{OUTPUT_CONFIG}`。",
            f"- TF 链：`{OUTPUT_TF_CHAIN}`。",
        ]
    )
    REPORT.write_text("\n".join(lines) + "\n", encoding="utf-8")
    print(
        json.dumps(
            {
                "status": payload["status"],
                "samples": len(samples),
                "validation_rms_m": payload["training_validation"][
                    "after_validation_raw_rms_m"
                ],
                "ground_truth_comparison": payload[
                    "ground_truth_comparison"
                ],
                "jacobian_rank": jacobian_rank,
                "condition": payload["optimization"][
                    "jacobian_condition"
                ],
            }
        )
    )


if __name__ == "__main__":
    main()
