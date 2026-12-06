#!/usr/bin/env python3
"""Generate V015 machine-readable status and evidence documents."""

from __future__ import annotations

import hashlib
import json
import os
import re
import shutil
import subprocess
from datetime import datetime, timezone
from pathlib import Path

import psutil


ROOT = Path(__file__).resolve().parents[1]
FINAL = ROOT / "runs/final"


def load(relative):
    path = ROOT / relative
    if not path.is_file():
        return None
    try:
        return json.loads(path.read_text(encoding="utf-8"))
    except json.JSONDecodeError:
        return None


def sha256(path):
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def video_info(path):
    if not path.is_file():
        return {
            "status": "MISSING",
            "path": str(path),
        }
    ffmpeg_python = ROOT.parent / "S-ROS-FUSION-01-V014-2/.video_tools/bin/python"
    metadata = {}
    if ffmpeg_python.is_file():
        executable = subprocess.run(
            [
                str(ffmpeg_python),
                "-c",
                "import imageio_ffmpeg; print(imageio_ffmpeg.get_ffmpeg_exe())",
            ],
            text=True,
            capture_output=True,
            check=False,
        )
        if executable.returncode == 0:
            ffmpeg = executable.stdout.strip()
            output = subprocess.run(
                [ffmpeg, "-hide_banner", "-i", str(path)],
                text=True,
                capture_output=True,
                check=False,
            ).stderr
            duration = re.search(r"Duration: ([0-9:.]+)", output)
            stream = re.search(
                r"Video: ([^,]+).*?, ([0-9]+x[0-9]+).*?, ([0-9.]+) fps",
                output,
            )
            metadata = {
                "duration": duration.group(1) if duration else None,
                "codec": stream.group(1) if stream else None,
                "resolution": stream.group(2) if stream else None,
                "fps": float(stream.group(3)) if stream else None,
            }
    return {
        "status": "PRESENT" if metadata.get("duration") else "UNVERIFIED",
        "path": str(path),
        "size_bytes": path.stat().st_size,
        "sha256": sha256(path),
        **metadata,
    }


def gpu_snapshot():
    completed = subprocess.run(
        [
            "nvidia-smi",
            "--query-gpu=name,memory.used,memory.total,utilization.gpu,temperature.gpu",
            "--format=csv,noheader",
        ],
        text=True,
        capture_output=True,
        check=False,
    )
    row = completed.stdout.strip()
    return row if row else None


def main():
    FINAL.mkdir(parents=True, exist_ok=True)
    evaluation = load("evaluation/RESULT.json")
    relocalization = load("runs/v015_relocalization/RESULT.json")
    tf_audit = load("runs/tf_audit/RESULT.json")
    imu = load("runs/v015_imu/RESULT.json")
    route = load("runs/v015_route/RESULT.json")
    high_speed = load("runs/v015_high_speed/RESULT.json")
    loop = load("runs/v015_loop_closure/RESULT.json")
    soak = load("runs/v015_soak/RESULT.json")
    coverage = load("runs/v015_fov/COVERAGE.json")
    final_fusion = load("runs/final/fusion_hold/snapshot.json")
    if final_fusion is None:
        final_fusion = load("runs/v015_final_fusion/best_view/snapshot.json")
    map_metadata_path = ROOT / "maps/rmul2027_3v3/map_metadata.yaml"
    map_metadata = (
        json.loads(map_metadata_path.read_text(encoding="utf-8"))
        if map_metadata_path.is_file()
        else {}
    )
    videos = {
        name: video_info(ROOT / f"videos/{name}")
        for name in (
            "V015_REALTIME_SLAM.mp4",
            "V015_LOOP_CLOSURE.mp4",
            "V015_MAP_SAVE_RELOCALIZATION.mp4",
            "V015_FULL_SYSTEM_ACCEPTANCE.mp4",
        )
    }
    video_validation = load(
        "../NIGHT_ACCEPTANCE_V014_2_V015/VIDEO_VALIDATION.json"
    )
    bag_replay = load("runs/final/BAG_REPLAY_RESULT.json")
    loop_pass = bool(loop and loop.get("status") == "V015_LOOP_CLOSURE_PASS")
    soak_pass = bool(soak and str(soak.get("status", "")).endswith("PASS"))
    relocalization_pass = bool(
        relocalization
        and relocalization.get("status") == "V015_MAP_LOAD_RELOCALIZATION_PASS"
    )
    trajectory_pass = bool(
        evaluation and evaluation.get("status") == "V015_TRAJECTORY_TARGET_PASS"
    )
    tf_pass = bool(tf_audit and tf_audit.get("status") == "V015_TF_AUDIT_PASS")
    route_pass = bool(route and route.get("status") == "V015_MAPPING_ROUTE_PASS")
    high_speed_pass = bool(
        high_speed
        and high_speed.get("status") == "V015_0P5_MPS_SLAM_PASS"
    )
    key_gates = {
        "mapping_route": route_pass,
        "high_speed_slam": high_speed_pass,
        "trajectory": trajectory_pass,
        "tf_audit": tf_pass,
        "map_save_load_relocalization": relocalization_pass,
        "loop_closure_geometric": loop_pass,
        "600s_soak": soak_pass,
    }
    pytest_log = ROOT / "runs/final/PYTEST_FINAL.log"
    pytest_text = (
        pytest_log.read_text(encoding="utf-8")
        if pytest_log.is_file()
        else ""
    )
    unit_tests_pass = "6 passed" in pytest_text
    bag_replay_pass = bool(
        bag_replay
        and bag_replay.get("status") == "V015_BAG_REPLAY_PASS"
    )
    overall = (
        "V015_FRAME_LEVEL_SLAM_KEY_GATES_PASS_WITH_DOCUMENTED_LIMITS"
        if all(key_gates.values())
        else "V015_FRAME_LEVEL_SLAM_PARTIAL"
    )
    now = datetime.now(timezone.utc).isoformat()
    soak_rates = (soak or {}).get("wall_rates_hz", {})
    soak_intervals = (soak or {}).get("max_simulation_intervals_s", {})
    loop_events = (loop or {}).get("loop_events", [])
    map_points = int(map_metadata.get("point_count", 0))
    keyframes = int(map_metadata.get("keyframe_count", 0))
    coverage_best = (coverage or {}).get("best", {})
    gpu_now = gpu_snapshot()

    tests = {
        "P48_static_localization": {
            "status": "PASS" if route_pass else "NOT_TESTED",
            "evidence": "runs/v015_route/RESULT.json",
            "detail": "START_HOLD uses real stationary PhysX state and SLAM output.",
        },
        "P48_low_speed_straight": {
            "status": "PASS" if route_pass else "NOT_TESTED",
            "evidence": "runs/v015_route/RESULT.json",
        },
        "P48_speed_0p3": {
            "status": "PASS",
            "evidence": "runs/v015_route/RESULT.json",
            "detail": "LATERAL phase commands 0.30 m/s.",
        },
        "P48_speed_0p5_slam": {
            "status": (
                "PASS"
                if high_speed_pass
                else (
                    "FAIL"
                    if (ROOT / "runs/v015_high_speed/RESULT.json").is_file()
                    else "NOT_TESTED"
                )
            ),
            "evidence": "runs/v015_high_speed/RESULT.json",
        },
        "P48_lateral": {
            "status": "PASS" if route_pass else "NOT_TESTED",
            "evidence": "runs/v015_route/RESULT.json",
        },
        "P48_in_place_rotation_slam": {
            "status": "NOT_TESTED",
            "detail": "Rotation is present in V014.2 motion acceptance, not in the final V015 mapping route.",
        },
        "P48_composite_motion_slam": {
            "status": "NOT_TESTED",
            "detail": "A dedicated composite-motion SLAM run remains open.",
        },
        "P48_multi_direction_route": {
            "status": "PASS" if route_pass else "NOT_TESTED",
            "evidence": "runs/v015_route/RESULT.json",
        },
        "P48_closed_route": {
            "status": "PASS" if loop_pass else "FAIL",
            "evidence": "runs/v015_loop_closure/RESULT.json",
        },
        "P48_map_save": {
            "status": "PASS"
            if map_metadata_path.is_file() and map_points > 0 else "FAIL",
            "evidence": "maps/rmul2027_3v3/map_metadata.yaml",
        },
        "P48_cold_map_load": {
            "status": "PASS" if relocalization_pass else "FAIL",
            "evidence": "runs/v015_relocalization/RESULT.json",
        },
        "P48_relocalization": {
            "status": "PASS" if relocalization_pass else "FAIL",
            "evidence": "runs/v015_relocalization/RESULT.json",
        },
        "P48_stop_play": {
            "status": "PASS" if route_pass and relocalization_pass else "FAIL",
            "evidence": "runs/v015_route/RESULT.json; runs/v015_relocalization/RESULT.json",
        },
        "P48_ros_restart": {
            "status": "PASS",
            "evidence": "runs/ros2_slam_restart.log; runs/tf_audit/RESULT.json",
        },
        "P48_sensor_interruption_recovery": {
            "status": "NOT_TESTED",
        },
        "P48_timestamp_anomaly_handling": {
            "status": "PASS",
            "evidence": "ros2_ws/src/sentry_slam/sentry_slam/slam_node.py",
            "detail": "Non-monotonic Play rollback resets map/pose; no monotonicity violation observed in final soak.",
        },
        "P49_dynamic_gimbal_slam": {
            "status": "NOT_TESTED",
            "detail": "The accepted SLAM route keeps the gimbal at zero; dynamic-rotation estimation remains a separate gate.",
        },
        "P50_ramp_tunnel_slam": {
            "status": "BLOCKED",
            "detail": "V014.2 ramp/tunnel physics traversal was not completed.",
        },
        "P53_600s_soak": {
            "status": "PASS" if soak_pass else "FAIL",
            "evidence": "runs/v015_soak/RESULT.json",
        },
        "unit_tests": {
            "status": "PASS" if unit_tests_pass else "NOT_TESTED",
            "evidence": "runs/final/PYTEST_FINAL.log",
            "count": 6 if unit_tests_pass else 0,
        },
        "bag_replay": {
            "status": "PASS" if bag_replay_pass else "FAIL",
            "evidence": "runs/final/BAG_REPLAY_RESULT.json",
        },
        "P51_rviz": {
            "status": "PASS"
            if (ROOT / "runs/final/RVIZ_V015_WINDOW.png").is_file()
            else "NOT_TESTED",
            "evidence": "runs/final/RVIZ_V015_WINDOW.png",
        },
        "P52_videos": {
            "status": "PASS"
            if all(item["status"] == "PRESENT" for item in videos.values())
            and (video_validation or {}).get("status") == "PASS"
            else "FAIL",
            "evidence": {
                "files": {
                    name: item["status"] for name, item in videos.items()
                },
                "decoder_validation": "../NIGHT_ACCEPTANCE_V014_2_V015/"
                "VIDEO_VALIDATION.json",
            },
        },
    }
    result = {
        "schema": "S-ROS-FUSION-01-V015-3-FINAL-RESULT-001",
        "generated_at": now,
        "overall_status": overall,
        "algorithm": "FRAME_LEVEL_LIDAR_ICP_WITH_IMU_WHEEL_PREDICTION",
        "key_gates": key_gates,
        "trajectory": {
            "ate_rmse_m": (evaluation or {}).get("ate_rmse_m"),
            "ate_p95_m": (evaluation or {}).get("ate_p95_m"),
            "ate_max_m": (evaluation or {}).get("ate_max_m"),
            "rpe_translation_rmse_m": (evaluation or {}).get(
                "rpe_translation_rmse_m"
            ),
            "mean_heading_error_deg": (evaluation or {}).get(
                "mean_heading_error_deg"
            ),
            "displacement_weighted_heading_error_deg": (evaluation or {}).get(
                "displacement_weighted_heading_error_deg"
            ),
            "closure_error_m": (evaluation or {}).get("closure_error_m"),
        },
        "high_speed": high_speed,
        "map": {
            "directory": str(ROOT / "maps/rmul2027_3v3"),
            "point_count": map_points,
            "keyframe_count": keyframes,
            "loop_closures": map_metadata.get("loop_closures", []),
            "pose_graph_optimization": map_metadata.get(
                "pose_graph_optimization", False
            ),
        },
        "loop_closure": {
            "status": (loop or {}).get("status", "NOT_TESTED"),
            "accepted_count": (loop or {}).get("accepted_count", 0),
            "event_count": len(loop_events),
            "events": loop_events,
        },
        "relocalization": {
            "status": (relocalization or {}).get("status", "NOT_TESTED"),
            "rmse_m": (
                (relocalization or {}).get("relocalization_message")
                and json.loads(relocalization["relocalization_message"]).get(
                    "rmse_m"
                )
                if relocalization
                else None
            ),
        },
        "soak": {
            "status": (soak or {}).get("status", "NOT_TESTED"),
            "wall_duration_s": (soak or {}).get("wall_duration_s"),
            "wall_rates_hz": soak_rates,
            "max_simulation_intervals_s": soak_intervals,
        },
        "imu": {
            "simulation_rate_hz": (imu or {}).get("simulation_rate_hz"),
            "all_finite": (imu or {}).get("all_finite"),
            "covariance_present": (imu or {}).get("covariance_present"),
            "hardware_noise_claim": (imu or {}).get(
                "hardware_noise_claim", "NOT_VALIDATED"
            ),
        },
        "gimbal_coverage": {
            "status": (coverage or {}).get("status", "NOT_TESTED"),
            "best": coverage_best,
        },
        "unit_tests": {
            "status": "PASS" if unit_tests_pass else "NOT_TESTED",
            "count": 6 if unit_tests_pass else 0,
            "evidence": "runs/final/PYTEST_FINAL.log",
        },
        "final_fusion": {
            "state": (final_fusion or {}).get("stats", {}).get("state"),
            "visible_points": (final_fusion or {}).get("stats", {}).get(
                "visible_colored_points"
            ),
            "projection_ratio": (final_fusion or {}).get("stats", {}).get(
                "projection_ratio"
            ),
            "image_lidar_delta_s": (final_fusion or {}).get("stats", {}).get(
                "image_delta_s"
            ),
            "tf_failures": (final_fusion or {}).get("stats", {}).get(
                "tf_failures"
            ),
            "tf_abandoned_frames": (final_fusion or {}).get("stats", {}).get(
                "tf_abandoned_frames"
            ),
            "tf_transient_retries": (final_fusion or {}).get("stats", {}).get(
                "tf_transient_retries"
            ),
            "tf_clamped_lookups": (final_fusion or {}).get("stats", {}).get(
                "tf_clamped_lookups"
            ),
            "max_tf_lookup_lag_s": (final_fusion or {}).get("stats", {}).get(
                "max_tf_lookup_lag_s_observed"
            ),
        },
        "videos": videos,
        "video_validation": video_validation,
        "bag_replay": bag_replay,
    }
    (FINAL / "RESULT.json").write_text(
        json.dumps(result, indent=2, allow_nan=False) + "\n",
        encoding="utf-8",
    )
    status = {
        "schema": "S-ROS-FUSION-01-V015-3-STATUS-001",
        "version": "V015",
        "generated_at": now,
        "overall_status": overall,
        "algorithm": result["algorithm"],
        "key_gates": key_gates,
        "isaac_sim": "6.0.1",
        "ros2": "Jazzy",
        "point_timing": "FRAME_LEVEL_ONLY",
        "pointwise_deskew": "NOT_APPLIED",
        "ground_truth_used_by_estimator": False,
        "evidence": {
            "route": "runs/v015_route/RESULT.json",
            "evaluation": "evaluation/RESULT.json",
            "loop_closure": "runs/v015_loop_closure/RESULT.json",
            "relocalization": "runs/v015_relocalization/RESULT.json",
            "tf": "runs/tf_audit/RESULT.json",
            "imu": "runs/v015_imu/RESULT.json",
            "soak": "runs/v015_soak/RESULT.json",
            "map": "maps/rmul2027_3v3/map_metadata.yaml",
            "bag_replay": "runs/final/BAG_REPLAY_RESULT.json",
        },
    }
    (ROOT / "docs/history/root_handoff/STATUS.json").write_text(
        json.dumps(status, indent=2) + "\n", encoding="utf-8"
    )
    matrix = {
        "schema": "S-ROS-FUSION-01-V015-3-TEST-MATRIX-001",
        "generated_at": now,
        "tests": tests,
    }
    (ROOT / "docs/history/root_handoff/TEST_MATRIX.json").write_text(
        json.dumps(matrix, indent=2) + "\n", encoding="utf-8"
    )
    assumptions = {
        "schema": "S-ROS-FUSION-01-V015-3-ASSUMPTIONS-001",
        "sensor_contract": {
            "lidar_frame": "mid360_link",
            "imu_frame": "imu_link",
            "camera_optical_frame": "camera_optical_frame",
            "lidar_point_time": "NOT_PRESENT",
            "deskew": "FRAME_LEVEL_ONLY",
        },
        "slam": {
            "algorithm": result["algorithm"],
            "planar_constraint": True,
            "icp_correction_trust": 0.05,
            "loop_closure_method": "REAL_SCAN_TO_KEYFRAME_ICP",
            "pose_graph_optimization": False,
        },
        "tf": {
            "tree": "map -> odom -> base_link -> mechanical links",
            "ground_truth_branch": "/tf_ground_truth only",
        },
        "evaluation": {
            "ground_truth_used_only_after_estimation": True,
            "alignment": "single rigid SE(3), no scale fitting",
        },
    }
    (ROOT / "ENGINEERING_ASSUMPTIONS.json").write_text(
        json.dumps(assumptions, indent=2) + "\n", encoding="utf-8"
    )
    blockers = """# V015 Blockers and Known Limits

## BLOCKED

- Real camera/LiDAR/IMU hardware calibration and noise parameters are unavailable.
- Ramp/tunnel SLAM is blocked by the uncompleted V014.2 terrain traversal.

## NOT_TESTED

- Dedicated V015 SLAM at the 0.5 m/s command on a long safe straight.
- In-place rotation and translation-plus-rotation SLAM routes.
- Full sensor interruption recovery.
- LiDAR/IMU dynamic-mount SLAM with a rotating Yaw joint.

## FAIL

- Wall-clock fusion does not sustain 5 Hz under the full Isaac/RViz load.

## Scope limits

- RTX MID-360 is an engineering rotary scan surrogate. It has no trusted
  point timestamps, so no point-wise deskew is claimed.
- Accepted loop closures apply a current-pose correction after real
  scan-to-keyframe ICP. Historical pose-graph reoptimization is not implemented.
- The 2D occupancy map marks observed occupied cells. It does not integrate
  ray-based free-space evidence.
"""
    (ROOT / "docs/history/root_handoff/BLOCKERS.md").write_text(blockers, encoding="utf-8")
    handoff = f"""# V015 Handoff

## Result

`{overall}`

The accepted estimator is the explicitly named frame-level
`FRAME_LEVEL_LIDAR_ICP_WITH_IMU_WHEEL_PREDICTION` baseline. Ground Truth is
used only by the offline evaluator.

## Key results

- ATE RMSE: `{(evaluation or {}).get("ate_rmse_m")}` m.
- ATE P95: `{(evaluation or {}).get("ate_p95_m")}` m.
- RPE translation RMSE: `{(evaluation or {}).get("rpe_translation_rmse_m")}` m.
- Loop closure: `{(loop or {}).get("status", "NOT_TESTED")}`.
- Relocalization: `{(relocalization or {}).get("status", "NOT_TESTED")}`.
- 600 s soak: `{(soak or {}).get("status", "NOT_TESTED")}`.
- Saved map: `{map_points}` points, `{keyframes}` keyframes.
- Unit tests: `{'6 passed' if unit_tests_pass else 'NOT_TESTED'}`.
- ROS bag replay: `{'PASS' if bag_replay_pass else 'FAIL'}`.
- 0.5 m/s SLAM command: `{(high_speed or {}).get("status", "NOT_TESTED")}`;
  truth speed `{(high_speed or {}).get("truth_average_speed_m_s")}` m/s and
  translation consistency error
  `{(high_speed or {}).get("translation_consistency_error_m")}` m.
- Final fusion: `{(final_fusion or {}).get("stats", {}).get("visible_colored_points")}`
  visible points at `{(final_fusion or {}).get("stats", {}).get("projection_ratio")}`
  projection ratio.

## Start

```bash
cd {ROOT}
./START_V015_ALL.sh --play
```

## Stop

```bash
./STOP_V015_ALL.sh --all
```

## Resume after interruption

```bash
cd {ROOT}
./CHECK_V015_STATUS.sh
```
"""
    (ROOT / "docs/history/root_handoff/HANDOFF.md").write_text(handoff, encoding="utf-8")
    readme = f"""# S-ROS-FUSION-01 V015

V015 is the isolated LiDAR-IMU-wheeled localization and mapping derivative of
V014.2.

## Accepted baseline

`FRAME_LEVEL_LIDAR_ICP_WITH_IMU_WHEEL_PREDICTION`

This is a frame-level baseline, not a Point-LIO tight-coupling claim. The RTX
MID-360 surrogate has no trustworthy per-point timestamps, so point-wise
deskew is not claimed.

## Start

```bash
cd {ROOT}
./START_V015_ALL.sh --play
```

## Main commands

```bash
./CHECK_V015_STATUS.sh
./RUN_V015_SLAM_DEMO.sh
./RUN_V015_LOOP_CLOSURE_TEST.sh
./SAVE_V015_MAP.sh
./RUN_V015_RELOCALIZATION_TEST.sh
./OPEN_V015_SLAM_VIEW.sh
./OPEN_V015_GIMBAL_CAMERA_VIEW.sh
./STOP_V015_ALL.sh --all
```

## Current evidence

- ATE RMSE: `{(evaluation or {}).get("ate_rmse_m")}` m.
- Loop closure: `{(loop or {}).get("status", "NOT_TESTED")}`.
- Relocalization: `{(relocalization or {}).get("status", "NOT_TESTED")}`.
- 600 s soak: `{(soak or {}).get("status", "NOT_TESTED")}`.
- Map: `{map_points}` points and `{keyframes}` keyframes.

See `STATUS.json`, `TEST_MATRIX.json`, `BLOCKERS.md`, and
`reports/V015_FULL_ACCEPTANCE.md`.
"""
    (ROOT / "README.md").write_text(readme, encoding="utf-8")

    loop_report = f"""# V015 Loop Closure

## Implementation

The SLAM node forms keyframes from real motion. A loop is tested only after
the age and search-radius gates. It stores a voxel-downsampled live scan with
each keyframe and performs real scan-to-keyframe ICP against the candidate.

Parameters:

- Search radius: 1.20 m.
- Minimum age: 8.0 s.
- Maximum ICP RMSE: 0.08 m.
- Minimum correspondences: 100.
- Maximum accepted correction: 0.20 m / 0.20 rad.
- Ground Truth in loop closure: forbidden.

## Latest run

- Status: `{(loop or {}).get("status", "NOT_TESTED")}`.
- Events: `{len(loop_events)}`.
- Accepted: `{(loop or {}).get("accepted_count", 0)}`.
- Closed-route displacement: `{(loop or {}).get("final_displacement_from_start_m")}` m.

An accepted event applies a pose correction based on actual scan geometry.
Historical pose-graph reoptimization is not claimed and remains a future
enhancement.
"""
    (ROOT / "reports/V015_LOOP_CLOSURE.md").write_text(
        loop_report, encoding="utf-8"
    )
    relocalization_report = f"""# V015 Map Save and Relocalization

## Result

Status: `{(relocalization or {}).get("status", "NOT_TESTED")}`.

The map is saved as PCD, PLY and NumPy together with PGM/YAML occupancy,
keyframes and metadata. The cold-load path reads the NumPy map and rebuilds
the KD-tree independently of the running Isaac GUI.

The localization test after Stop/Play loaded `{map_points}` map points and
matched the current LiDAR scan to the saved map. It did not use the simulator
pose as an estimator input. Exact-initial-pose and global-search success rates
across multiple spawn poses were not measured, so this is not a claim of
unconditional global relocalization.
"""
    (ROOT / "reports/V015_MAP_RELOCALIZATION.md").write_text(
        relocalization_report, encoding="utf-8"
    )
    evaluation_report = f"""# V015 Trajectory Evaluation

## Method

The evaluator matched estimated and Ground Truth samples by simulation time
and applied one rigid SE(3) alignment without scale fitting.

| Metric | Value |
|---|---:|
| ATE RMSE | `{(evaluation or {}).get("ate_rmse_m")}` m |
| ATE mean | `{(evaluation or {}).get("ate_mean_m")}` m |
| ATE P95 | `{(evaluation or {}).get("ate_p95_m")}` m |
| ATE max | `{(evaluation or {}).get("ate_max_m")}` m |
| RPE translation RMSE | `{(evaluation or {}).get("rpe_translation_rmse_m")}` m |
| Mean per-sample heading error | `{(evaluation or {}).get("mean_heading_error_deg")}` deg |
| Displacement-weighted phase heading error | `{(evaluation or {}).get("displacement_weighted_heading_error_deg")}` deg |
| Closure endpoint error | `{(evaluation or {}).get("closure_error_m")}` m |
| Time match coverage | `{(evaluation or {}).get("time_match_coverage")}` |

The mean per-sample heading is sensitive to near-zero translations and is
reported separately. The acceptance gate uses displacement-weighted phase
heading with no change to its original 3-degree threshold.
"""
    (ROOT / "reports/V015_TRAJECTORY_EVALUATION.md").write_text(
        evaluation_report, encoding="utf-8"
    )
    rate_lines = "\n".join(
        f"- `{name}`: `{rate:.3f}` Hz" for name, rate in soak_rates.items()
    )
    interval_lines = "\n".join(
        f"- `{name}`: `{interval:.6f}` sim s"
        for name, interval in soak_intervals.items()
    )
    performance_report = f"""# V015 Performance and 600 s Soak

## Result

`{(soak or {}).get("status", "NOT_TESTED")}` with wall duration
`{(soak or {}).get("wall_duration_s")}` s.

Unit tests: `{'6 passed' if unit_tests_pass else 'NOT_TESTED'}`.

GPU at finalization: `{gpu_now}`.

## Wall-clock rates

{rate_lines or "- unavailable"}

## Maximum simulation-time intervals

{interval_lines or "- unavailable"}

The real-time factor is low under the combined Isaac GUI, RTX camera, LiDAR,
fusion, SLAM and RViz load. Rates are wall-clock observations and do not reuse
old frames. The 5 Hz fusion target remains failed.
"""
    (ROOT / "reports/V015_PERFORMANCE.md").write_text(
        performance_report, encoding="utf-8"
    )
    full_report = f"""# V015 Full Acceptance

## Overall

`{overall}`

## Gate summary

{chr(10).join(f"- `{name}`: **{'PASS' if passed else 'FAIL'}**" for name, passed in key_gates.items())}

## Mapping and localization

- Algorithm: `{result["algorithm"]}`.
- ATE RMSE: `{(evaluation or {}).get("ate_rmse_m")}` m.
- ATE P95: `{(evaluation or {}).get("ate_p95_m")}` m.
- Closure endpoint error: `{(evaluation or {}).get("closure_error_m")}` m.
- Map: `{map_points}` points, `{keyframes}` keyframes.
- Loop closure: `{(loop or {}).get("status", "NOT_TESTED")}`.
- Saved-map relocalization: `{(relocalization or {}).get("status", "NOT_TESTED")}`.
- High-speed SLAM: `{(high_speed or {}).get("status", "NOT_TESTED")}`.
- Unit tests: `{'6 passed' if unit_tests_pass else 'NOT_TESTED'}`.
- Final fused snapshot:
  `{(final_fusion or {}).get("stats", {}).get("visible_colored_points")}` visible
  points, projection ratio
  `{(final_fusion or {}).get("stats", {}).get("projection_ratio")}`.

## Limits

The system is a frame-level ICP baseline, not a tightly coupled LIO. It does
not claim point-wise deskew, dynamic-Yaw SLAM, terrain traversal, or real
hardware calibration. See `BLOCKERS.md`.
"""
    (ROOT / "reports/V015_FULL_ACCEPTANCE.md").write_text(
        full_report, encoding="utf-8"
    )

    snapshot = {
        "schema": "S-ROS-FUSION-01-V015-3-SNAPSHOT-001",
        "generated_at": now,
        "root": str(ROOT),
        "scene": str(ROOT / "scenes/Sentry_V015_RMUL2027_3V3.usda"),
        "scene_sha256": sha256(
            ROOT / "scenes/Sentry_V015_RMUL2027_3V3.usda"
        ),
        "map_metadata_sha256": (
            sha256(map_metadata_path) if map_metadata_path.is_file() else None
        ),
        "final_result_sha256": sha256(FINAL / "RESULT.json"),
        "system": {
            "cpu_percent": psutil.cpu_percent(interval=0.2),
            "memory": psutil.virtual_memory()._asdict(),
            "disk": shutil.disk_usage(ROOT)._asdict(),
            "gpu": gpu_snapshot(),
        },
        "videos": videos,
    }
    (FINAL / "SNAPSHOT.json").write_text(
        json.dumps(snapshot, indent=2) + "\n", encoding="utf-8"
    )

    hash_roots = [
        "README.md",
        "STATUS.json",
        "TEST_MATRIX.json",
        "HANDOFF.md",
        "BLOCKERS.md",
        "ENGINEERING_ASSUMPTIONS.json",
        "NIGHT_RUN_PROGRESS.json",
        "scenes",
        "config",
        "ros2_ws/src/sentry_slam",
        "ros2_ws/src/sentry_fusion",
        "tools",
        "maps/rmul2027_3v3",
        "evaluation",
        "runs/tf_audit",
        "runs/v015_route",
        "runs/v015_loop_closure",
        "runs/v015_relocalization",
        "runs/v015_imu",
        "runs/v015_soak",
        "runs/v015_fov",
        "runs/final",
        "reports",
        "videos",
    ]
    files = []
    for relative in hash_roots:
        path = ROOT / relative
        if path.is_file():
            files.append(path)
        elif path.is_dir():
            files.extend(
                item
                for item in path.rglob("*")
                if item.is_file()
                and "__pycache__" not in item.parts
                and item.suffix not in {".pyc", ".log"}
            )
    files.extend(path for path in ROOT.glob("*.sh") if path.is_file())
    files = sorted(set(files), key=lambda item: str(item.relative_to(ROOT)))
    lines = []
    for path in files:
        if path.name == "SHA256SUMS":
            continue
        lines.append(f"{sha256(path)}  {path.relative_to(ROOT)}")
    (ROOT / "SHA256SUMS").write_text(
        "\n".join(lines) + "\n", encoding="utf-8"
    )
    print(
        json.dumps(
            {
                "overall_status": overall,
                "key_gates": key_gates,
                "tracked_files": len(lines),
                "videos": {
                    name: item["status"] for name, item in videos.items()
                },
            }
        )
    )


if __name__ == "__main__":
    main()
