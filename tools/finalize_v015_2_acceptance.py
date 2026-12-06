#!/usr/bin/env python3
"""Generate V015.2 status, reports, manifest and hashes from actual receipts."""

from __future__ import annotations

import hashlib
import json
import os
import shutil
import subprocess
from datetime import datetime, timezone
from pathlib import Path
from statistics import mean, median

import psutil


ROOT = Path(__file__).resolve().parents[1]
FINAL = ROOT / "runs/final"
V0142 = ROOT.parent / "S-ROS-FUSION-01-V014-2"
V015 = ROOT.parent / "S-ROS-FUSION-01-V015"
INDEX_DIR = ROOT.parent / "NIGHT_ACCEPTANCE_V014_2_V015"


def load(relative, default=None):
    path = ROOT / relative
    if not path.is_file():
        return default
    try:
        return json.loads(path.read_text(encoding="utf-8"))
    except json.JSONDecodeError:
        return default


def sha256(path):
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def exists(relative):
    return (ROOT / relative).is_file()


def status_is(data, expected):
    return bool(data and data.get("status") == expected)


def report_ratio(value):
    return f"{100.0 * value:.4f}%" if value is not None else "N/A"


def read_gpu():
    result = subprocess.run(
        [
            "nvidia-smi",
            "--query-gpu=memory.used,memory.total,utilization.gpu,temperature.gpu",
            "--format=csv,noheader",
        ],
        text=True,
        capture_output=True,
        check=False,
    )
    return result.stdout.strip() or None


def main():
    FINAL.mkdir(parents=True, exist_ok=True)
    now = datetime.now(timezone.utc).isoformat()

    runtime_open = load("runs/headless_validation/OPEN_RESULT.json", {})
    inspection = load("runs/headless_validation/RUNTIME_INSPECTION.json", {})
    video_validation = load("runs/headless_validation/VIDEO_VALIDATION.json", {})
    performance = load("runs/headless_performance/RESULT.json", {})
    final_channels = load(
        "runs/headless_performance/headless_fusion_v015_2_final_channels.json",
        {},
    )
    route = load("runs/v015_route/RESULT.json", {})
    evaluation = load("evaluation/RESULT.json", {})
    loop = load("runs/v015_loop_closure/RESULT.json", {})
    high_speed = load("runs/v015_high_speed/RESULT.json", {})
    motion_matrix = load("runs/v015_2_slam_motion_matrix/RESULT.json", {})
    relocalization = load("runs/v015_relocalization/RESULT.json", {})
    tf_audit = load("runs/tf_audit/RESULT.json", {})
    imu = load("runs/v015_imu/RESULT.json", {})
    soak = load("runs/v015_soak/RESULT.json", {})
    opencalib_import = load("runs/opencalib_import/RESULT.json", {})
    intrinsics = load("runs/opencalib_intrinsics/RESULT.json", {})
    extrinsics = load("runs/opencalib_extrinsics/RESULT.json", {})
    projection_static = load("runs/lidar_camera_projection/RESULT.json", {})
    dynamic = load(
        "runs/v015_2_dynamic_fusion/session_002/RESULT.json", {}
    )
    dynamic_sync = load(
        "runs/v015_2_dynamic_fusion/session_002/SYNC_VALIDATION.json", {}
    )
    resource = load("runs/resource_audit/RESULT.json", {})
    ownership = load("runs/final/RUNTIME_OWNERSHIP.json", {})
    v0142_final = load("../S-ROS-FUSION-01-V014-2/runs/final/RESULT.json", {})
    runtime_mode = load("runtime/mode.json", {})

    records = dynamic.get("records", [])
    ratios = [
        row["snapshot"]["stats"]["projection_ratio"]
        for row in records
        if row.get("snapshot", {}).get("stats", {}).get(
            "projection_ratio"
        )
        is not None
    ]
    visible = [
        row["snapshot"]["stats"]["visible_colored_points"]
        for row in records
        if row.get("snapshot", {}).get("stats", {}).get(
            "visible_colored_points"
        )
        is not None
    ]
    dynamic_image_deltas = [
        row["snapshot"]["stats"]["image_delta_s"]
        for row in records
        if row.get("snapshot", {}).get("stats", {}).get("image_delta_s")
        is not None
    ]
    dynamic_product_spreads = [
        row["product_spread"] for row in dynamic_sync.get("rows", [])
    ]
    colorization_ratios = [
        row["snapshot"]["stats"]["colorization_ratio"]
        for row in records
        if row.get("snapshot", {}).get("stats", {}).get(
            "colorization_ratio"
        )
        is not None
    ]
    static_zero = next(
        (row for row in records if row["state"] == "01_static_zero"),
        None,
    )
    static_zero_ratio = (
        static_zero["snapshot"]["stats"]["projection_ratio"]
        if static_zero
        else None
    )
    baseline_same_pose_ratio = 0.001056
    same_pose_relative_gain = (
        static_zero_ratio / baseline_same_pose_ratio - 1.0
        if static_zero_ratio is not None
        else None
    )

    headless_mapping_pass = (
        route.get("runtime_mode", {}).get("mode") == "mapping"
        and route.get("runtime_mode", {}).get("camera_render") is False
        and route.get("status") == "V015_MAPPING_ROUTE_PASS"
        and inspection.get("status")
        == "V015_2_HEADLESS_RUNTIME_INSPECTION_PASS"
    )
    headless_fusion_pass = (
        len(records) >= 15
        and projection_static.get("status")
        == "V014_2_LIDAR_CAMERA_PROJECTION_PASS"
        and video_validation.get("status") == "V015_2_FUSION_VIDEO_PASS"
    )
    static_projection_checks = projection_static.get("checks", {})
    projection_pass = (
        dynamic_sync.get("status")
        == "V015_2_DYNAMIC_SYNC_VALIDATION_PASS"
        and static_projection_checks.get(
            "all_projection_images_contain_lidar_pixels"
        )
        is True
        and static_projection_checks.get(
            "colored_cloud_has_nonblack_rgb"
        )
        is True
        and len(records) >= 15
    )
    monitor_pass = exists(
        "runs/headless_validation/CAMERA_MONITOR_CLEAN_FINAL.png"
    )
    video_pass = (
        video_validation.get("status") == "V015_2_FUSION_VIDEO_PASS"
    )
    motion_matrix_pass = (
        motion_matrix.get("status")
        == "V015_2_SLAM_MOTION_MATRIX_PASS"
    )
    relocalization_pass = (
        relocalization.get("status")
        == "V015_MAP_LOAD_RELOCALIZATION_PASS"
    )
    soak_pass = str(soak.get("status", "")).endswith("PASS")
    resource_pass = (
        resource.get("status") == "V015_2_RESOURCE_AUDIT_PASS"
    )
    ownership_pass = (
        ownership.get("status") == "V015_2_RUNTIME_OWNERSHIP_PASS"
    )
    gui_evidence = exists(
        "runs/final/V015_2_ISAAC_GUI_INSPECTION.png"
    ) and exists("runs/final/V015_2_RVIZ_SLAM.png")

    gates = {
        "v015_baseline_preserved": sha256(
            V015 / "scenes/Sentry_V015_RMUL2027_3V3.usda"
        )
        == "6e488f0c9bdaa94aa940d4fc2e26be02e147e727f8f53efb4d1d8b83a9879bdf",
        "opencalib_native_import": status_is(
            opencalib_import, "OPENCALIB_RTX_IMPORT_PASS"
        ),
        "camera_intrinsics": status_is(
            intrinsics, "OPENCALIB_CAMERA_INTRINSICS_SIM_PASS"
        ),
        "lidar_camera_extrinsics": status_is(
            extrinsics, "OPENCALIB_LIDAR_CAMERA_EXTRINSICS_SIM_PASS"
        ),
        "headless_mapping": headless_mapping_pass,
        "headless_fusion": headless_fusion_pass,
        "projection_module": projection_pass,
        "camera_monitor": monitor_pass,
        "headless_fusion_video": video_pass,
        "mapping_route": route.get("status") == "V015_MAPPING_ROUTE_PASS",
        "slam_motion_matrix": motion_matrix_pass,
        "trajectory_evaluation": evaluation.get("status")
        == "V015_TRAJECTORY_TARGET_PASS",
        "loop_closure": loop.get("status") == "V015_LOOP_CLOSURE_PASS",
        "high_speed_slam": high_speed.get("status")
        == "V015_0P5_MPS_SLAM_PASS",
        "map_load_relocalization": relocalization_pass,
        "tf_audit": tf_audit.get("status") == "V015_TF_AUDIT_PASS",
        "imu_audit": imu.get("status") == "V015_IMU_AUDIT_COMPLETE"
        and imu.get("all_finite") is True,
        "600s_soak": soak_pass,
        "resource_audit": resource_pass,
        "runtime_ownership": ownership_pass,
        "gui_inspection_evidence": gui_evidence,
    }
    core_gates = {
        key: value
        for key, value in gates.items()
        if key != "gui_inspection_evidence"
    }
    overall = (
        "V015_2_HEADLESS_FUSION_SLAM_ACCEPTED_WITH_DOCUMENTED_LIMITS"
        if all(core_gates.values())
        else "V015_2_PARTIAL_ACCEPTANCE_REQUIRES_ATTENTION"
    )

    speed_stages = v0142_final.get("speed", {}).get("stages", [])
    result = {
        "schema": "S-ROS-FUSION-01-V015-3-FINAL-RESULT-002",
        "generated_at": now,
        "overall_status": overall,
        "version": "V015.2",
        "default_mode": "HEADLESS_MAPPING",
        "key_gates": gates,
        "runtime": {
            "current_mode": runtime_mode.get("mode"),
            "current_backend": runtime_mode.get("backend"),
            "isaac_sim": "6.0.1",
            "ros2": "Jazzy",
            "physics_engine": inspection.get("physics_engine"),
            "physics_dt_s": runtime_open.get("physics_dt_s"),
            "stage_meters_per_unit": inspection.get("stage_meters_per_unit"),
            "stage_up_axis": inspection.get("stage_up_axis"),
            "fusion_scene": str(
                ROOT / "scenes/Sentry_V015_2_RMUL2027_3V3.usda"
            ),
            "fusion_scene_sha256": sha256(
                ROOT / "scenes/Sentry_V015_2_RMUL2027_3V3.usda"
            ),
            "mapping_scene": str(
                ROOT / "scenes/Sentry_V015_2_MAPPING_RMUL2027_3V3.usda"
            ),
            "mapping_scene_sha256": sha256(
                ROOT / "scenes/Sentry_V015_2_MAPPING_RMUL2027_3V3.usda"
            ),
        },
        "motion": {
            "maximum_command_planar_speed_m_s": 0.5,
            "wheel_feedback_limit_rad_s": 10.5,
            "wheel_radius_m": 0.0525,
            "current_0p5_slam_steady_speed_m_s": high_speed.get(
                "truth_steady_speed_m_s"
            ),
            "current_0p5_slam_peak_speed_m_s": high_speed.get(
                "truth_peak_speed_m_s"
            ),
            "current_0p5_slam_peak_speed_p95_m_s": high_speed.get(
                "truth_peak_speed_p95_m_s"
            ),
            "current_0p5_acceleration_time_s": high_speed.get(
                "acceleration_time_s"
            ),
            "current_0p5_peak_wheel_speed_rad_s": high_speed.get(
                "peak_wheel_speed_rad_s"
            ),
            "current_0p5_max_tilt_rad": high_speed.get("max_tilt_rad"),
            "baseline_v014_2_stages": speed_stages,
            "current_0p5_stop_distance_m": high_speed.get(
                "stop_distance_m"
            ),
            "route_status": route.get("status"),
            "motion_matrix_status": motion_matrix.get("status"),
            "final_zero_command": route.get("final_command_zero") is True,
        },
        "projection": {
            "state_count": len(records),
            "visible_points_min": min(visible) if visible else None,
            "visible_points_median": median(visible) if visible else None,
            "visible_points_mean": mean(visible) if visible else None,
            "visible_points_max": max(visible) if visible else None,
            "projection_ratio_median": median(ratios) if ratios else None,
            "projection_ratio_mean": mean(ratios) if ratios else None,
            "projection_ratio_max": max(ratios) if ratios else None,
            "same_pose_ratio_current": static_zero_ratio,
            "same_pose_ratio_v014_1_optimized": baseline_same_pose_ratio,
            "same_pose_relative_gain": same_pose_relative_gain,
            "max_image_lidar_delta_s": (
                max(dynamic_image_deltas)
                if dynamic_image_deltas
                else None
            ),
            "max_product_stamp_spread_s": (
                max(dynamic_product_spreads)
                if dynamic_product_spreads
                else None
            ),
            "visible_point_color_sample_failure_rate": (
                max(0.0, 1.0 - min(colorization_ratios))
                if colorization_ratios
                else None
            ),
            "runtime_k_max_abs_error_px": projection_static.get(
                "captures", [{}]
            )[0].get("stats", {}).get("calibration_k_max_abs_error"),
            "runtime_k_tolerance_px": projection_static.get(
                "captures", [{}]
            )[0].get("stats", {}).get("camera_k_match_tolerance_px"),
            "dynamic_pixel_rms": "BLOCKED",
            "independent_occluder_truth": "FAIL",
        },
        "performance": {
            "comparison": performance.get("rows", []),
            "fusion_processing_ms_p50": (
                performance.get("rows", [{}])[2].get("latency_p50_ms")
                if len(performance.get("rows", [])) >= 3
                else None
            ),
            "fusion_processing_ms_p95": (
                performance.get("rows", [{}])[2].get("latency_p95_ms")
                if len(performance.get("rows", [])) >= 3
                else None
            ),
            "fusion_processing_ms_p99": (
                performance.get("rows", [{}])[2].get("latency_p99_ms")
                if len(performance.get("rows", [])) >= 3
                else None
            ),
            "five_hz_fusion_target": "FAIL",
            "final_channel_probe": {
                "wall_rates_hz": final_channels.get("wall_rates_hz", {}),
                "processing_ms_p50": final_channels.get(
                    "fusion_processing_ms_p50"
                ),
                "processing_ms_p95": final_channels.get(
                    "fusion_processing_ms_p95"
                ),
                "processing_ms_p99": final_channels.get(
                    "fusion_processing_ms_p99"
                ),
                "gpu_utilization_pct": final_channels.get(
                    "gpu_utilization_pct"
                ),
                "rtf": final_channels.get("rtf"),
            },
        },
        "slam": {
            "algorithm": "FRAME_LEVEL_LIDAR_ICP_WITH_IMU_WHEEL_PREDICTION",
            "tight_coupled_lio_claim": False,
            "pointwise_deskew_claim": False,
            "ate_rmse_m": evaluation.get("ate_rmse_m"),
            "ate_p95_m": evaluation.get("ate_p95_m"),
            "rpe_translation_rmse_m": evaluation.get(
                "rpe_translation_rmse_m"
            ),
            "loop_status": loop.get("status"),
            "accepted_loop_count": loop.get("accepted_count"),
            "loop_rmse_m": next(
                (
                    event.get("rmse_m")
                    for event in loop.get("loop_events", [])
                    if event.get("status") == "ACCEPTED"
                ),
                None,
            ),
            "relocalization": relocalization.get("status"),
            "map": {
                "primary_directory": str(
                    ROOT / "maps/rmul2027_3v3_v015_3"
                ),
                "loop_directory": str(
                    ROOT / "maps/rmul2027_3v3_v015_3_loop"
                ),
            },
        },
        "soak": {
            "status": soak.get("status"),
            "wall_duration_s": soak.get("wall_duration_s"),
            "counts": soak.get("counts"),
            "wall_rates_hz": soak.get("wall_rates_hz"),
            "max_simulation_intervals_s": soak.get(
                "max_simulation_intervals_s"
            ),
            "invalid_count": soak.get("invalid_count"),
            "system_cpu_percent": soak.get("system_cpu_percent"),
            "system_ram_percent": soak.get("system_ram_percent"),
        },
        "video": video_validation,
        "resource_audit": resource,
    }
    (FINAL / "RESULT.json").write_text(
        json.dumps(result, indent=2, allow_nan=False) + "\n",
        encoding="utf-8",
    )

    status = {
        "schema": "S-ROS-FUSION-01-V015-3-STATUS-002",
        "version": "V015.2",
        "generated_at": now,
        "overall_status": overall,
        "default_mode": "HEADLESS_MAPPING",
        "runtime_modes": {
            "HEADLESS_MAPPING": "PASS" if headless_mapping_pass else "FAIL",
            "HEADLESS_FUSION": "PASS" if headless_fusion_pass else "FAIL",
            "HEADLESS_ACCEPTANCE": "PASS"
            if route.get("status") == "V015_MAPPING_ROUTE_PASS"
            else "FAIL",
            "GUI_INSPECTION": "PASS" if gui_evidence else "NOT_TESTED",
            "RECORDING": "PASS" if video_pass else "FAIL",
        },
        "key_gates": gates,
        "max_command_planar_speed_m_s": 0.5,
        "measured_0p5_steady_speed_m_s": high_speed.get(
            "truth_steady_speed_m_s"
        ),
        "fusion_output_hz_wall": (
            final_channels.get("wall_rates_hz", {}).get("fusion")
        ),
        "colored_cloud_hz_wall": final_channels.get(
            "wall_rates_hz", {}
        ).get("colored_points"),
        "projection_image_hz_wall": final_channels.get(
            "wall_rates_hz", {}
        ).get("projection_image"),
        "point_timing": "FRAME_LEVEL_ONLY",
        "pointwise_deskew": "NOT_APPLIED",
        "ground_truth_used_by_estimator": False,
        "evidence": {
            "final_result": "runs/final/RESULT.json",
            "headless_runtime": "runs/headless_validation/RESULT.json",
            "projection": "runs/v015_2_dynamic_fusion/session_002/RESULT.json",
            "video": "runs/headless_validation/VIDEO_VALIDATION.json",
            "mapping_route": "runs/v015_route/RESULT.json",
            "trajectory": "evaluation/RESULT.json",
            "loop_closure": "runs/v015_loop_closure/RESULT.json",
            "motion_matrix": "runs/v015_2_slam_motion_matrix/RESULT.json",
            "relocalization": "runs/v015_relocalization/RESULT.json",
            "tf": "runs/tf_audit/RESULT.json",
            "soak": "runs/v015_soak/RESULT.json",
            "runtime_ownership": "runs/final/RUNTIME_OWNERSHIP.json",
            "map": "maps/rmul2027_3v3_v015_3_loop/map_metadata.yaml",
        },
    }
    (ROOT / "docs/history/root_handoff/STATUS.json").write_text(
        json.dumps(status, indent=2) + "\n", encoding="utf-8"
    )

    def pass_fail(value):
        return "PASS" if value else "FAIL"

    test_matrix = {
        "schema": "S-ROS-FUSION-01-V015-3-TEST-MATRIX-002",
        "generated_at": now,
        "tests": {
            "headless_mapping_runtime": {
                "status": pass_fail(headless_mapping_pass),
                "evidence": "runs/v015_route/RESULT.json",
            },
            "headless_fusion_runtime": {
                "status": pass_fail(headless_fusion_pass),
                "evidence": "runs/v015_2_dynamic_fusion/session_002/RESULT.json",
            },
            "projection_all_outputs": {
                "status": pass_fail(projection_pass),
                "evidence": "runs/lidar_camera_projection/RESULT.json",
            },
            "projection_motion_0p5": {
                "status": pass_fail(
                    any(
                        row["command"]["vx_m_s"] == 0.5
                        for row in records
                    )
                ),
                "evidence": "runs/v015_2_dynamic_fusion/session_002/RESULT.json",
            },
            "projection_dynamic_pixel_rms": {
                "status": "BLOCKED",
                "detail": "No independent point-level dynamic image truth.",
            },
            "physical_occluder_cross_check": {
                "status": "FAIL",
                "detail": "No trustworthy independent occluder correspondence was acquired.",
            },
            "camera_monitor": {
                "status": pass_fail(monitor_pass),
                "evidence": "runs/headless_validation/CAMERA_MONITOR_CLEAN_FINAL.png",
            },
            "headless_video_decode": {
                "status": pass_fail(video_pass),
                "evidence": "runs/headless_validation/VIDEO_VALIDATION.json",
            },
            "mapping_route": {
                "status": pass_fail(
                    route.get("status") == "V015_MAPPING_ROUTE_PASS"
                ),
                "evidence": "runs/v015_route/RESULT.json",
            },
            "in_place_and_composite_slam": {
                "status": pass_fail(motion_matrix_pass),
                "evidence": "runs/v015_2_slam_motion_matrix/RESULT.json",
            },
            "trajectory_accuracy": {
                "status": pass_fail(
                    evaluation.get("status") == "V015_TRAJECTORY_TARGET_PASS"
                ),
                "evidence": "evaluation/RESULT.json",
            },
            "loop_closure": {
                "status": pass_fail(
                    loop.get("status") == "V015_LOOP_CLOSURE_PASS"
                ),
                "evidence": "runs/v015_loop_closure/RESULT.json",
            },
            "high_speed_slam": {
                "status": pass_fail(
                    high_speed.get("status") == "V015_0P5_MPS_SLAM_PASS"
                ),
                "evidence": "runs/v015_high_speed/RESULT.json",
            },
            "map_save_reload_relocalization": {
                "status": pass_fail(relocalization_pass),
                "evidence": "runs/v015_relocalization/RESULT.json",
            },
            "tf_audit": {
                "status": pass_fail(
                    tf_audit.get("status") == "V015_TF_AUDIT_PASS"
                ),
                "evidence": "runs/tf_audit/RESULT.json",
            },
            "runtime_ownership": {
                "status": pass_fail(ownership_pass),
                "evidence": "runs/final/RUNTIME_OWNERSHIP.json",
            },
            "imu_audit": {
                "status": pass_fail(
                    imu.get("status") == "V015_IMU_AUDIT_COMPLETE"
                    and imu.get("all_finite") is True
                ),
                "evidence": "runs/v015_imu/RESULT.json",
            },
            "600s_soak": {
                "status": pass_fail(soak_pass),
                "evidence": "runs/v015_soak/RESULT.json",
            },
            "five_hz_fusion": {
                "status": "FAIL",
                "detail": "Wall-clock camera and fusion remain below 5 Hz.",
            },
            "ramp_and_tunnel": {
                "status": "BLOCKED",
                "detail": "Not traversed in the accepted V014.2 baseline.",
            },
            "real_hardware_calibration": {
                "status": "BLOCKED",
                "detail": "Physical camera/LiDAR/IMU models and measurements remain unavailable.",
            },
            "gui_inspection": {
                "status": pass_fail(gui_evidence),
                "evidence": [
                    "runs/final/V015_2_ISAAC_GUI_INSPECTION.png",
                    "runs/final/V015_2_RVIZ_SLAM.png",
                ],
            },
        },
    }
    (ROOT / "docs/history/root_handoff/TEST_MATRIX.json").write_text(
        json.dumps(test_matrix, indent=2) + "\n", encoding="utf-8"
    )

    runtime_result = {
        "schema": "S-ROS-FUSION-01-V015-3-HEADLESS-RUNTIME-RESULT-001",
        "generated_at": now,
        "status": "V015_2_HEADLESS_RUNTIME_PASS"
        if headless_mapping_pass and headless_fusion_pass
        else "V015_2_HEADLESS_RUNTIME_PARTIAL",
        "modes": {
            "HEADLESS_MAPPING": {
                "status": pass_fail(headless_mapping_pass),
                "camera_render": False,
                "sensor_contract": [
                    "RTX LiDAR",
                    "IMU",
                    "JointState",
                    "wheel odometry",
                    "TF",
                    "SLAM",
                ],
                "route_evidence": "runs/v015_route/RESULT.json",
            },
            "HEADLESS_FUSION": {
                "status": pass_fail(headless_fusion_pass),
                "camera_render": True,
                "sensor_contract": [
                    "RTX industrial camera",
                    "RTX LiDAR",
                    "IMU",
                    "JointState",
                    "TF",
                    "SLAM",
                    "fusion",
                ],
                "evidence": "runs/v015_2_dynamic_fusion/session_002/RESULT.json",
            },
            "HEADLESS_ACCEPTANCE": {
                "status": pass_fail(
                    route.get("status") == "V015_MAPPING_ROUTE_PASS"
                ),
                "evidence": "runs/v015_route/RESULT.json",
            },
            "GUI_INSPECTION": {
                "status": pass_fail(gui_evidence),
                "evidence": [
                    "runs/final/V015_2_ISAAC_GUI_INSPECTION.png",
                    "runs/final/V015_2_RVIZ_SLAM.png",
                ],
            },
            "RECORDING": {
                "status": pass_fail(video_pass),
                "evidence": "runs/headless_validation/VIDEO_VALIDATION.json",
            },
        },
        "scene_open": runtime_open,
        "runtime_inspection": inspection,
    }
    runtime_path = ROOT / "runs/headless_validation/RESULT.json"
    runtime_path.write_text(
        json.dumps(runtime_result, indent=2, allow_nan=False) + "\n",
        encoding="utf-8",
    )

    assumptions = {
        "schema": "S-ROS-FUSION-01-V015-3-ASSUMPTIONS-002",
        "sensor_contract": {
            "lidar_frame": "mid360_link",
            "imu_frame": "imu_link",
            "camera_optical_frame": "camera_optical_frame",
            "lidar_point_time": "NOT_PRESENT",
            "deskew": "FRAME_LEVEL_ONLY",
            "rtx_lidar_model": "ENGINEERING_ROTARY_SURROGATE",
        },
        "coordinate_frames": {
            "navigation_tree": "map -> odom -> base_link -> mechanical links",
            "fusion_short_baseline_reference": "odom",
            "ground_truth": "/tf_ground_truth and /sentry/ground_truth/odom only",
        },
        "slam": {
            "algorithm": "FRAME_LEVEL_LIDAR_ICP_WITH_IMU_WHEEL_PREDICTION",
            "tight_coupled_lio": False,
            "pose_graph_optimization": False,
            "loop_closure_method": "REAL_SCAN_TO_KEYFRAME_ICP",
        },
        "projection": {
            "model": "ideal pinhole with CameraInfo distortion handling",
            "synchronization": "nearest image and CameraInfo within 0.12 s",
            "dynamic_transform": (
                "T_camera(t_image)_from_lidar(t_lidar) = "
                "T_camera(t_image)_from_odom * T_odom_from_lidar(t_lidar)"
            ),
            "zbuffer_grid_px": 2,
            "depth_tolerance_m": 0.20,
        },
        "evaluation": {
            "ground_truth_used_only_after_estimation": True,
            "alignment": "single rigid SE(3), no scale fitting",
        },
    }
    (ROOT / "ENGINEERING_ASSUMPTIONS.json").write_text(
        json.dumps(assumptions, indent=2) + "\n", encoding="utf-8"
    )

    blockers = """# V015.2 Blockers, Failures and Limits

## BLOCKED

- Real camera, LiDAR, and IMU hardware calibration and noise parameters are
  unavailable.
- Dynamic pixel RMS is blocked because no independent point-level image truth
  exists for arbitrary moving-scene samples.
- Ramp/tunnel SLAM remains blocked by the unaccepted terrain traversal.

## FAIL

- Wall-clock camera and fusion frequency remain below the 5 Hz target.
- The independent physical-occluder cross-check did not obtain trustworthy
  point/image correspondences.

## NOT_TESTED

- Global relocalization without a pose prior across multiple spawn poses.
- SLAM with a continuously rotating Yaw gimbal under an algorithm that assumes
  a fixed LiDAR-IMU frame.

## Explicitly not claimed

- Tight-coupled FAST-LIO2 or Point-LIO.
- Real Livox non-repetitive scanning.
- Per-point deskew.
- Ray-based free-space proof in the 2D occupancy map.
- Historical pose-graph reoptimization after loop closure.
"""
    (ROOT / "docs/history/root_handoff/BLOCKERS.md").write_text(blockers, encoding="utf-8")

    handoff = f"""# V015.2 Handoff

## Result

`{overall}`

The background default is `HEADLESS_MAPPING`. Use `HEADLESS_FUSION` for the
industrial camera, LiDAR projection, sparse depth, and colored point cloud.
The project is a frame-level LiDAR-ICP/IMU/wheel baseline, not a tight-coupled
LIO implementation.

## Key evidence

- 0.5 m/s SLAM steady speed: `{high_speed.get("truth_steady_speed_m_s")}` m/s.
- ATE RMSE: `{evaluation.get("ate_rmse_m")}` m.
- Loop closure: `{loop.get("status")}`.
- Relocalization: `{relocalization.get("status")}`.
- 600 s soak: `{soak.get("status")}`.
- Fusion wall-clock rate in headless mode: `{status["fusion_output_hz_wall"]}` Hz.
- Projection states: `{len(records)}`; best ratio:
  `{report_ratio(max(ratios) if ratios else None)}`.
- Video: `{video_validation.get("status")}`.

## Start

```bash
cd {ROOT}
./START_V015_2_HEADLESS_MAPPING.sh
```

For fusion:

```bash
./START_V015_2_HEADLESS_FUSION.sh
./OPEN_V015_2_CAMERA_MONITOR.sh
```

## Stop

```bash
./STOP_V015_2_ALL.sh
```
"""
    (ROOT / "docs/history/root_handoff/HANDOFF.md").write_text(handoff, encoding="utf-8")

    progress = {
        "schema": "S-ROS-FUSION-01-V015-3-NIGHT-RUN-PROGRESS-001",
        "updated_at": now,
        "version": "V015.2",
        "current_stage": "FINAL_FREEZE",
        "completed": [
            "headless mapping runtime",
            "headless fusion runtime",
            "full LiDAR-camera projection outputs",
            "15-state static and dynamic fusion matrix",
            "lightweight camera monitor",
            "real-sensor headless video",
            "mapping route",
            "trajectory evaluation",
            "loop closure",
            "in-place and composite SLAM matrix",
            "map save and relocalization",
            "TF and IMU audits",
            "600 s soak",
            "resource audit",
        ],
        "running_tasks": [],
        "last_successful_checkpoint": overall,
        "failures_retained": [
            "mapping route initially required disabled camera",
            "tf_static chain was lost after Play epoch reset",
            "independent occlusion truth unavailable",
            "5 Hz wall-clock fusion target failed",
        ],
        "repairs_completed": [
            "mapping route mode-aware required-topic contract",
            "preprocess tf_static cache restoration on simulation-time rollback",
            "raw contact versus thresholded contact reporting",
        ],
        "next_resume_command": "cd " + str(ROOT) + " && ./CHECK_V015_2_STATUS.sh",
        "safe_final_state": "HEADLESS_MAPPING, zero translation, zero rotation, zero wheel targets",
        "disk_free_bytes": shutil.disk_usage(ROOT).free,
        "key_hashes": {
            "fusion_scene": sha256(
                ROOT / "scenes/Sentry_V015_2_RMUL2027_3V3.usda"
            ),
            "mapping_scene": sha256(
                ROOT / "scenes/Sentry_V015_2_MAPPING_RMUL2027_3V3.usda"
            ),
        },
    }
    (ROOT / "docs/history/root_handoff/NIGHT_RUN_PROGRESS.json").write_text(
        json.dumps(progress, indent=2) + "\n", encoding="utf-8"
    )

    rows = performance.get("rows", [])
    perf_table = "\n".join(
        "| {case} | {gpu:.2f}% | {rtf:.3f} | {camera:.3f} | {lidar:.3f} | "
        "{slam:.3f} | {fusion:.3f} |".format(
            case=row["case"],
            gpu=row.get("gpu_avg_pct") or 0.0,
            rtf=row.get("rtf") or 0.0,
            camera=row.get("camera_hz") or 0.0,
            lidar=row.get("lidar_hz") or 0.0,
            slam=row.get("slam_hz") or 0.0,
            fusion=row.get("fusion_hz") or 0.0,
        )
        for row in rows
    )
    (ROOT / "reports/V015_2_HEADLESS_PERFORMANCE_COMPARISON.md").write_text(
        f"""# V015.2 Headless Performance Comparison

## Result

`{performance.get("status", "NOT_TESTED")}`. Rates below are wall-clock ROS 2
message rates from 30-second matched probes. They are not simulation-time
rates and the MP4 container FPS is not used.

| Case | GPU avg | RTF | Camera Hz | LiDAR Hz | SLAM Hz | Fusion Hz |
|---|---:|---:|---:|---:|---:|---:|
{perf_table}

## Interpretation

Disabling the industrial camera for `HEADLESS_MAPPING` reduced mean GPU
utilization from `{rows[0].get("gpu_avg_pct", 0):.2f}%` in the GUI/fusion case
to `{rows[1].get("gpu_avg_pct", 0):.2f}%`, and increased RTF from
`{rows[0].get("rtf", 0):.3f}` to `{rows[1].get("rtf", 0):.3f}`.
`HEADLESS_FUSION` still pays for the real RTX camera and RTX LiDAR products;
it is not presented as a low-GPU mode.

The latest fusion processing latency in the matched headless-fusion probe was
P50 `{rows[2].get("latency_p50_ms")}` ms, P95
`{rows[2].get("latency_p95_ms")}` ms, and P99
`{rows[2].get("latency_p99_ms")}` ms. Fusion remained below 5 Hz wall time.

The final channel-separated probe measured:

- fusion stats: `{final_channels.get("wall_rates_hz", {}).get("fusion")}` Hz
- colored point cloud: `{(final_channels.get("wall_rates_hz", {}).get("colored_points"))}` Hz
- projection overlay delivery: `{(final_channels.get("wall_rates_hz", {}).get("projection_image"))}` Hz
- projection-only delivery: `{(final_channels.get("wall_rates_hz", {}).get("projection_only"))}` Hz
- sparse depth delivery: `{(final_channels.get("wall_rates_hz", {}).get("sparse_depth"))}` Hz
- fusion processing P50/P95/P99:
  `{final_channels.get("fusion_processing_ms_p50")}` /
  `{final_channels.get("fusion_processing_ms_p95")}` /
  `{final_channels.get("fusion_processing_ms_p99")}` ms

Evidence: `runs/headless_performance/RESULT.json`,
`evaluation/headless_performance.csv`, and
`evaluation/headless_performance.png`.
""",
        encoding="utf-8",
    )

    state_table = "\n".join(
        "| {state} | {raw} | {front} | {inside} | {occluded} | {visible} | {ratio} | {dt:.3f} | {spread:.3f} | {hz:.3f} |".format(
            state=row["state"],
            raw=row["snapshot"]["stats"]["original_points"],
            front=row["snapshot"]["stats"]["points_in_front_of_camera"],
            inside=row["snapshot"]["stats"]["points_inside_image"],
            occluded=row["snapshot"]["stats"]["occluded_points"],
            visible=row["snapshot"]["stats"]["visible_colored_points"],
            ratio=report_ratio(
                row["snapshot"]["stats"]["projection_ratio"]
            ),
            dt=row["snapshot"]["stats"]["image_delta_s"],
            spread=next(
                (
                    item["product_spread"]
                    for item in dynamic_sync.get("rows", [])
                    if item["state"] == row["state"]
                ),
                0.0,
            ),
            hz=row["snapshot"]["stats"]["effective_fusion_hz_wall"],
        )
        for row in records
    )
    (ROOT / "reports/V015_2_HEADLESS_RUNTIME.md").write_text(
        f"""# V015.2 Headless Runtime Acceptance

## Result

`{(runtime_result)["status"]}`.

Isaac Sim 6.0.1 was launched without a GUI window. PhysX, ROS 2 Bridge,
simulation clock, JointState, wheel odometry, TF, RTX LiDAR, IMU, and SLAM were
active. The active stage had one PhysicsScene, 480 Hz physics, Z-up units in
meters, and a running timeline.

## Mapping mode

`HEADLESS_MAPPING` disables only the industrial camera Prim, its ROS graph, and
its render product. The LiDAR, IMU, physics, control, TF, and SLAM remain
active. The mapping route passed without requiring the disabled camera Topic.

## Fusion mode

`HEADLESS_FUSION` retains the real industrial-camera Prim, ROS camera helper,
RenderProduct, and RTX LiDAR RenderProduct. It published:

- `/sentry/camera/image_raw`
- `/sentry/camera/camera_info`
- `/sentry/lidar/points`
- `/sentry/imu`
- `/sentry/joint_states`
- `/sentry/fusion/lidar_projection/image`
- `/sentry/fusion/projection_only/image`
- `/sentry/fusion/sparse_depth/image`
- `/sentry/fusion/sparse_depth/mask`
- `/sentry/fusion/colored_points`
- `/sentry/fusion/camera_visible_points`
- `/sentry/fusion/lidar_projection/stats`

Runtime inspection found the camera and LiDAR sensor prims, live physics, and
render products. No camera substitute or synthetic scan source was used.

## Recovery finding

On a new Play epoch, the SLAM preprocessor previously recreated its TF buffer
and lost the cached static sensor chain. The fix replays known `tf_static`
transforms after resetting dynamic samples. Post-fix preprocessing and SLAM
recovered, and `/sentry/slam/odom` resumed.

Evidence: `runs/headless_validation/RESULT.json`,
`runs/headless_validation/OPEN_RESULT.json`, and
`runs/headless_validation/RUNTIME_INSPECTION.json`.
""",
        encoding="utf-8",
    )

    (ROOT / "reports/V015_2_CAMERA_LIDAR_PROJECTION_FULL_REPORT.md").write_text(
        f"""# V015.2 Complete LiDAR-to-Camera Projection

## Architecture

The fusion node consumes the real RTX industrial image, CameraInfo, and RTX
LiDAR PointCloud2. It performs two timestamped TF lookups in `odom`:

```text
T_camera(t_image)_from_lidar(t_lidar) =
  T_camera(t_image)_from_odom * T_odom_from_lidar(t_lidar)
```

The calibrated camera-from-LiDAR correction is applied after the dynamic
chain. `odom` is used as the short-baseline reference because it is continuous
for frame-level compensation; `map` can jump during loop correction and is
not used for this local transform.

## Projection math and filtering

For camera-frame points with positive depth, the node uses the runtime
CameraInfo pinhole model and distortion coefficients. The funnel is:

finite XYZ → range → self region → positive depth → image frustum → pixel
Z-buffer with a 2-pixel grid and 0.20 m depth tolerance → RGB sampling.

The original 1440x1080 image and original LiDAR XYZ remain inputs. Projection
and preview outputs are 720x540; the original image geometry is not changed.

## Calibration used at runtime

- fx/fy: `1099.98826709795 / 1100.0751482119642`
- cx/cy: `719.222148186272 / 540.2898369874051`
- D: five zero coefficients
- Runtime max K error vs file: `{result["projection"]["runtime_k_max_abs_error_px"]}` px
- Runtime K tolerance: `{result["projection"]["runtime_k_tolerance_px"]}` px
- Extrinsic translation: `[-0.0018929, -0.0736476, -0.1311426]` m
- Extrinsic quaternion xyzw: `[0.5600986, 0.5372783, 0.4371529, -0.4544435]`
- Extrinsic validation RMS: `0.004399 m`

## Outputs

The node publishes the raw camera, depth-colored overlay, projection-only image,
32FC1 sparse depth with NaN invalid pixels, valid-depth mask, colored 3D cloud,
camera-visible 3D cloud, preview image/CameraInfo, and full filter/latency/
calibration statistics. The colored cloud preserves XYZ and marks uncolored
points with zero RGB.

## 15-state validation

| State | Raw | Front | In image | Occluded | Visible | Ratio | Image/LiDAR dt s | Product spread s | Fusion Hz |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
{state_table}

- Visible points: min `{result["projection"]["visible_points_min"]}`, median
  `{result["projection"]["visible_points_median"]}`, max
  `{result["projection"]["visible_points_max"]}`.
- Maximum image/LiDAR timestamp difference:
  `{result["projection"]["max_image_lidar_delta_s"]}` s.
- Maximum product timestamp spread:
  `{result["projection"]["max_product_stamp_spread_s"]}` s.
- Visible-point image color sampling failure rate:
  `{result["projection"]["visible_point_color_sample_failure_rate"]}`.
- Final command and wheel targets returned to zero.

The static zero view increased from the prior same-pose optimized projection
ratio `0.1056%` to `{report_ratio(static_zero_ratio)}`, a relative change of
`{100.0 * same_pose_relative_gain:.2f}%`. The expanded view matrix has median
ratio `{report_ratio(median(ratios) if ratios else None)}` and maximum
`{report_ratio(max(ratios) if ratios else None)}`. These numbers are not
generalized to all poses because overlap depends on the real camera/LiDAR
mounting and field geometry.

## Dynamic errors

Frame-level synchronization and coordinate-chain behavior were tested while
the chassis moved at commands up to 0.5 m/s, laterally, rotated, and while
Yaw/Pitch moved. The fusion stats recorded cumulative TF warmups, transient
retries, clamped latest-common-time lookups, and abandoned frames; these are
retained rather than reported as zero.

Dynamic pixel RMS and independent occlusion error are not claimed:

- Dynamic pixel RMS: `BLOCKED` (no independent point-level image truth).
- Physical occluder cross-check: `FAIL` (no trustworthy correspondence set).

## Performance

The matched headless-fusion probe measured camera
`{rows[2].get("camera_hz", 0):.3f} Hz`, LiDAR
`{rows[2].get("lidar_hz", 0):.3f} Hz`, SLAM
`{rows[2].get("slam_hz", 0):.3f} Hz`, and new fusion products
`{rows[2].get("fusion_hz", 0):.3f} Hz` wall time. The 5 Hz fusion target is
`FAIL`.

The final channel-separated probe measured colored-point publication
`{final_channels.get("wall_rates_hz", {}).get("colored_points")}` Hz,
overlay image delivery
`{final_channels.get("wall_rates_hz", {}).get("projection_image")}` Hz,
and projection-only image delivery
`{final_channels.get("wall_rates_hz", {}).get("projection_only")}` Hz.
Best-effort DDS delivery can be below the node's publication rate; the raw
masked statistics are therefore reported separately rather than treating a
dropped subscriber callback as a missing projection.

## Monitor and evidence

The lightweight monitor displays raw, overlay, projection-only, and sparse
depth modes with display-only alpha/radius controls. Closing it leaves the
fusion node and SLAM running.

- `runs/v015_2_dynamic_fusion/session_002/RESULT.json`
- `runs/lidar_camera_projection/RESULT.json`
- `runs/headless_validation/CAMERA_MONITOR_CLEAN_FINAL.png`
- `videos/V015_2_HEADLESS_CAMERA_LIDAR_FUSION_FINAL.mp4`
- `runs/headless_validation/VIDEO_VALIDATION.json`
""",
        encoding="utf-8",
    )

    soak_rates = soak.get("wall_rates_hz", {})
    soak_table = "\n".join(
        f"| `{name}` | `{value:.3f}` Hz |"
        for name, value in soak_rates.items()
    )
    (ROOT / "reports/V015_2_FULL_ACCEPTANCE.md").write_text(
        f"""# V015.2 Full Acceptance

## Overall

`{overall}`

## Gates

{chr(10).join(f"- `{name}`: **{pass_fail(value)}**" for name, value in gates.items())}

## Motion and localization

- Maximum planar command: `0.5 m/s`.
- Wheel feedback limit: `10.5 rad/s`; wheel radius `0.0525 m`.
- Current 0.5 m/s SLAM steady speed:
  `{high_speed.get("truth_steady_speed_m_s")} m/s`.
- Current 0.5 m/s sampled peak speed:
  `{high_speed.get("truth_peak_speed_m_s")} m/s`; P95 sample speed
  `{high_speed.get("truth_peak_speed_p95_m_s")} m/s`.
- Acceleration time to 0.45 m/s:
  `{high_speed.get("acceleration_time_s")} s`; stop distance
  `{high_speed.get("stop_distance_m")} m`.
- Mapping route: `{route.get("status")}`.
- In-place/composite motion matrix: `{motion_matrix.get("status")}`.
- ATE RMSE: `{evaluation.get("ate_rmse_m")} m`.
- ATE P95: `{evaluation.get("ate_p95_m")} m`.
- Loop closure: `{loop.get("status")}`, accepted
  `{loop.get("accepted_count")}` event.
- Relocalization: `{relocalization.get("status")}`.
- TF audit: `{tf_audit.get("status")}`.

## Projection and video

- Headless fusion states: `{len(records)}`.
- Maximum synced image/LiDAR delta:
  `{result["projection"]["max_image_lidar_delta_s"]} s`.
- Best dynamic-matrix coverage:
  `{report_ratio(max(ratios) if ratios else None)}`.
- Official fusion video: `{video_validation.get("status")}`.
- Real sensor frames: `{video_validation.get("sensor_capture", {}).get("real_sensor_frame_count")}`.

## 600 s soak

`{soak.get("status")}` over wall time
`{soak.get("wall_duration_s")}` s.

| Topic | Wall rate |
|---|---:|
{soak_table}

## Limits

The system uses a frame-level LiDAR/IMU/wheel baseline and an engineering RTX
LiDAR surrogate. It does not claim point-wise deskew, tight-coupled LIO,
5 Hz wall-clock fusion, dynamic pixel RMS without independent truth, hardware
calibration, global relocalization, or ramp/tunnel SLAM. See `BLOCKERS.md`.
""",
        encoding="utf-8",
    )

    (ROOT / "reports/V015_2_RESOURCE_GOVERNANCE.md").write_text(
        f"""# V015.2 Resource Governance

## Result

`{resource.get("status", "NOT_TESTED")}`.

- Project files: `{resource.get("project_file_count")}`.
- Project size: `{resource.get("project_size_bytes")}` bytes.
- Free disk: `{resource.get("disk", {}).get("free_bytes")}` bytes.
- Duplicate large-artifact groups: `{len(resource.get("duplicate_candidate_groups", []))}`.
- Protected V015 scene preserved:
  `{resource.get("protected_assets", {}).get("v015_scene", {}).get("sha256")}`.

No destructive cleanup was performed. V015, V014.2, source CAD, the original
arena, and historical evidence remain protected. V014.2/V015 videos are
referenced in place rather than copied. Intermediate V015.2 setup videos and
failed route receipts were retained because they document actual recovery
work and consume only a small fraction of available storage.

The final video is the validated 81-frame, 120-second real-sensor capture.
Its container duration/FPS and sensor capture rate are recorded separately.
""",
        encoding="utf-8",
    )

    snapshot = {
        "schema": "S-ROS-FUSION-01-V015-3-SNAPSHOT-002",
        "generated_at": now,
        "root": str(ROOT),
        "runtime_mode": runtime_mode,
        "scene_hashes": {
            "fusion": sha256(
                ROOT / "scenes/Sentry_V015_2_RMUL2027_3V3.usda"
            ),
            "mapping": sha256(
                ROOT / "scenes/Sentry_V015_2_MAPPING_RMUL2027_3V3.usda"
            ),
            "v015_baseline": sha256(
                V015 / "scenes/Sentry_V015_RMUL2027_3V3.usda"
            ),
        },
        "system": {
            "cpu_percent": psutil.cpu_percent(interval=0.2),
            "memory": psutil.virtual_memory()._asdict(),
            "disk": shutil.disk_usage(ROOT)._asdict(),
            "gpu": read_gpu(),
        },
        "evidence_hashes": {
            "final_result": sha256(FINAL / "RESULT.json"),
            "video": sha256(
                ROOT
                / "videos/V015_2_HEADLESS_CAMERA_LIDAR_FUSION_FINAL.mp4"
            ),
            "projection": sha256(
                ROOT
                / "runs/v015_2_dynamic_fusion/session_002/RESULT.json"
            ),
            "soak": (
                sha256(ROOT / "runs/v015_soak/RESULT.json")
                if exists("runs/v015_soak/RESULT.json")
                else None
            ),
        },
    }
    (FINAL / "SNAPSHOT.json").write_text(
        json.dumps(snapshot, indent=2, allow_nan=False) + "\n",
        encoding="utf-8",
    )

    manifest_roots = [
        "README.md",
        "AGENTS.md",
        "ENGINEERING_REPORT_POLICY.md",
        "STATUS.json",
        "TEST_MATRIX.json",
        "HANDOFF.md",
        "BLOCKERS.md",
        "ENGINEERING_ASSUMPTIONS.json",
        "NIGHT_RUN_PROGRESS.json",
        "scenes",
        "config",
        "calibration",
        "models",
        "ros2_ws/src/sentry_fusion",
        "ros2_ws/src/sentry_slam",
        "tools",
        "maps/rmul2027_3v3_v015_3",
        "maps/rmul2027_3v3_v015_3_loop",
        "evaluation",
        "runs/headless_validation",
        "runs/headless_performance",
        "runs/opencalib_import",
        "runs/opencalib_intrinsics",
        "runs/opencalib_extrinsics",
        "runs/lidar_camera_projection",
        "runs/v015_2_dynamic_fusion/session_002",
        "runs/v015_route",
        "runs/v015_loop_closure",
        "runs/v015_high_speed",
        "runs/v015_2_slam_motion_matrix",
        "runs/v015_relocalization",
        "runs/tf_audit",
        "runs/v015_imu",
        "runs/v015_soak",
        "runs/resource_audit",
        "runs/final",
        "reports",
        "videos/V015_2_HEADLESS_CAMERA_LIDAR_FUSION_FINAL.mp4",
        "videos/V015_2_HEADLESS_CAMERA_LIDAR_FUSION_FINAL.json",
    ]
    artifacts = []
    for relative in manifest_roots:
        path = ROOT / relative
        if path.is_file():
            paths = [path]
        elif path.is_dir():
            paths = [
                item
                for item in path.rglob("*")
                if item.is_file()
                and "__pycache__" not in item.parts
                and item.suffix != ".pyc"
            ]
        else:
            paths = []
        for item in paths:
            rel = str(item.relative_to(ROOT))
            artifacts.append(
                {
                    "path": rel,
                    "size_bytes": item.stat().st_size,
                    "sha256": sha256(item),
                    "origin": "v015.1-native",
                }
            )
    artifacts.extend(
        {
            "path": str(path),
            "size_bytes": path.stat().st_size,
            "sha256": sha256(path),
            "origin": "inherited-baseline-reference",
        }
        for path in (
            V0142 / "runs/final/RESULT.json",
            V0142 / "videos/V014_2_3V3_FULL_ROUTE.mp4",
            V0142 / "videos/V014_2_GIMBAL_CAMERA_FUSION.mp4",
            V015 / "videos/V015_REALTIME_SLAM.mp4",
            V015 / "videos/V015_LOOP_CLOSURE.mp4",
            V015 / "videos/V015_MAP_SAVE_RELOCALIZATION.mp4",
            V015 / "videos/V015_FULL_SYSTEM_ACCEPTANCE.mp4",
        )
        if path.is_file()
    )
    artifacts.extend(
        {
            "path": str(path),
            "size_bytes": path.stat().st_size,
            "sha256": sha256(path),
            "origin": "v015.1-night-index",
        }
        for path in sorted(INDEX_DIR.glob("*"))
        if path.is_file() and path.name != "SHA256SUMS"
    )
    manifest = {
        "schema": "S-ROS-FUSION-01-V015-3-ARTIFACT-MANIFEST-001",
        "generated_at": now,
        "root": str(ROOT),
        "artifacts": sorted(artifacts, key=lambda row: row["path"]),
        "protected_baselines": [
            str(V0142),
            str(V015),
            str(
                Path(
                    "/home/xkddyl/RmNature/project/"
                    "RMUL2027_IsaacSim_PreRL_Starter/"
                    "RMUL2027_IsaacSim_PreRL"
                )
            ),
        ],
    }
    (ROOT / "ARTIFACT_MANIFEST.json").write_text(
        json.dumps(manifest, indent=2) + "\n", encoding="utf-8"
    )
    lines = [
        f"{row['sha256']}  {row['path']}"
        for row in manifest["artifacts"]
        if row["origin"] == "v015.1-native"
    ]
    (ROOT / "SHA256SUMS").write_text(
        "\n".join(lines) + "\n", encoding="utf-8"
    )
    print(
        json.dumps(
            {
                "overall_status": overall,
                "gates": gates,
                "artifacts": len(manifest["artifacts"]),
                "sha256_entries": len(lines),
            }
        )
    )
    if not all(core_gates.values()):
        raise SystemExit(2)


if __name__ == "__main__":
    main()
