#!/usr/bin/env python3
"""Capture joint OpenCalib board observations for LiDAR-camera calibration."""

from __future__ import annotations

import json
import argparse
import shutil
import subprocess
import sys
import time
from datetime import datetime, timezone
from pathlib import Path

import cv2
import numpy as np


ROOT = Path(__file__).resolve().parents[1]
OUTPUT = ROOT / "calibration/datasets/extrinsics/session_001"
BOARD_REQUEST = ROOT / "runtime/calibration_board.json"
BOARD_STATE = ROOT / "runs/opencalib_scene/BOARD_STATE.json"
OBSERVABILITY = ROOT / "runs/opencalib_scene/RUNTIME_OBSERVABILITY.json"
SNAPSHOT = ROOT / "tools/capture_opencalib_snapshot.py"
GUI_LINK = ROOT / "tools/gui_link.py"
SET_BOARD = ROOT / "tools/set_opencalib_board.py"
INSPECT = ROOT / "tools/inspect_opencalib_runtime.py"
PATTERN = (17, 7)


def build_poses():
    tilts = (
        (0.0, 0.0),
        (12.0, 0.0),
        (-12.0, 0.0),
        (0.0, 12.0),
        (0.0, -12.0),
        (10.0, 10.0),
        (-10.0, -10.0),
        (8.0, -12.0),
        (-8.0, 12.0),
    )
    x_offsets = (-0.25, 0.0, 0.25, -0.18, 0.18, 0.0)
    y_offsets = (-0.20, 0.05, 0.25)
    heights = (0.95, 1.05, 1.15, 1.25, 1.30, 1.35)
    yaw_offsets = (0.0, 8.0, -8.0, 4.0, -4.0)
    poses = []
    for index in range(18):
        roll, pitch = tilts[index % len(tilts)]
        poses.append(
            {
                "index": index + 1,
                "board_id": "joint_four_hole",
                "position_m": [
                    4.89637 + x_offsets[index % len(x_offsets)],
                    0.1 + y_offsets[index % len(y_offsets)],
                    0.0,
                ],
                "yaw_deg": -90.0 + yaw_offsets[index % len(yaw_offsets)],
                "height_m": heights[index % len(heights)],
                "slider_rotation_xyz_deg": [roll, pitch, 0.0],
            }
        )
    poses.extend(
        [
            {
                "index": 19,
                "board_id": "joint_four_hole",
                "position_m": [4.79637, 0.0, 0.0],
                "yaw_deg": -95.0,
                "height_m": 1.0,
                "slider_rotation_xyz_deg": [5.0, 5.0, 0.0],
            },
            {
                "index": 20,
                "board_id": "joint_four_hole",
                "position_m": [4.99637, 0.1, 0.0],
                "yaw_deg": -85.0,
                "height_m": 1.1,
                "slider_rotation_xyz_deg": [-5.0, -5.0, 0.0],
            },
            {
                "index": 21,
                "board_id": "joint_four_hole",
                "position_m": [4.69637, 0.25, 0.0],
                "yaw_deg": -92.0,
                "height_m": 1.2,
                "slider_rotation_xyz_deg": [15.0, -5.0, 0.0],
            },
            {
                "index": 22,
                "board_id": "joint_four_hole",
                "position_m": [5.09637, 0.05, 0.0],
                "yaw_deg": -88.0,
                "height_m": 1.3,
                "slider_rotation_xyz_deg": [-15.0, 5.0, 0.0],
            },
            {
                "index": 23,
                "board_id": "joint_four_hole",
                "position_m": [4.89637, 0.30, 0.0],
                "yaw_deg": -90.0,
                "height_m": 1.15,
                "slider_rotation_xyz_deg": [5.0, -15.0, 0.0],
            },
            {
                "index": 24,
                "board_id": "joint_four_hole",
                "position_m": [4.74637, -0.05, 0.0],
                "yaw_deg": -85.0,
                "height_m": 1.25,
                "slider_rotation_xyz_deg": [-5.0, 15.0, 0.0],
            },
        ]
    )
    return poses


def run_gui_script(path, output_path, timeout):
    result = subprocess.run(
        [
            sys.executable,
            str(GUI_LINK),
            "run-file",
            "--file",
            str(path),
            "--allow-remote-exec",
            "--timeout",
            str(timeout),
        ],
        cwd=ROOT,
        text=True,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        check=False,
        timeout=timeout + 30,
    )
    output_path.write_text(result.stdout, encoding="utf-8")
    return result


def detect_corners(path):
    image = cv2.imread(str(path), cv2.IMREAD_GRAYSCALE)
    if image is None:
        return False, None, None
    flags = cv2.CALIB_CB_NORMALIZE_IMAGE | cv2.CALIB_CB_EXHAUSTIVE
    found, corners = cv2.findChessboardCornersSB(image, PATTERN, flags)
    if not found:
        found, corners = cv2.findChessboardCorners(
            image,
            PATTERN,
            flags | cv2.CALIB_CB_ADAPTIVE_THRESH,
        )
        if found:
            corners = cv2.cornerSubPix(
                image,
                corners,
                (11, 11),
                (-1, -1),
                (
                    cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER,
                    80,
                    1.0e-4,
                ),
            )
    return bool(found), corners, image


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--start-index", type=int, default=1)
    args = parser.parse_args()
    OUTPUT.mkdir(parents=True, exist_ok=True)
    summary_path = OUTPUT / "CAPTURE_SUMMARY.json"
    if args.start_index > 1 and summary_path.is_file():
        summary = json.loads(summary_path.read_text(encoding="utf-8"))
        summary["resume_start_index"] = args.start_index
    else:
        summary = {
            "schema": "S-ROS-FUSION-01-V015-3-EXTRINSIC-CAPTURE-001",
            "started_utc": datetime.now(timezone.utc).isoformat(),
            "board_id": "joint_four_hole",
            "pattern_inner_corners": list(PATTERN),
            "square_m": 0.05,
            "samples": [],
        }
    previous_stamp = 0.0
    accepted = sum(
        bool(sample.get("accepted")) for sample in summary["samples"]
    )
    for pose in build_poses():
        if pose["index"] < args.start_index:
            continue
        sample_dir = OUTPUT / f"sample_{pose['index']:02d}"
        sample_dir.mkdir(parents=True, exist_ok=True)
        BOARD_REQUEST.write_text(
            json.dumps(pose, indent=2) + "\n", encoding="utf-8"
        )
        set_result = run_gui_script(
            SET_BOARD, sample_dir / "set_board.log", 120
        )
        if set_result.returncode != 0:
            row = {**pose, "accepted": False, "failure": "SET_BOARD_FAILED"}
            summary["samples"].append(row)
            summary_path.write_text(
                json.dumps(summary, indent=2) + "\n", encoding="utf-8"
            )
            continue
        inspect_result = run_gui_script(
            INSPECT, sample_dir / "inspect.log", 120
        )
        if inspect_result.returncode != 0 or not OBSERVABILITY.is_file():
            row = {
                **pose,
                "accepted": False,
                "failure": "OBSERVABILITY_FAILED",
            }
            summary["samples"].append(row)
            summary_path.write_text(
                json.dumps(summary, indent=2) + "\n", encoding="utf-8"
            )
            continue
        shutil.copy2(OBSERVABILITY, sample_dir / "observability.json")
        time.sleep(1.5)
        capture = subprocess.run(
            [
                sys.executable,
                str(SNAPSHOT),
                "--output",
                str(sample_dir),
                "--timeout",
                "35",
                "--min-stamp",
                f"{previous_stamp:.9f}",
            ],
            cwd=ROOT,
            text=True,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            check=False,
            timeout=45,
        )
        (sample_dir / "capture.log").write_text(
            capture.stdout, encoding="utf-8"
        )
        if capture.returncode != 0:
            row = {**pose, "accepted": False, "failure": "SNAPSHOT_FAILED"}
            summary["samples"].append(row)
            summary_path.write_text(
                json.dumps(summary, indent=2) + "\n", encoding="utf-8"
            )
            continue
        capture_record = json.loads(
            (sample_dir / "capture.json").read_text(encoding="utf-8")
        )
        previous_stamp = float(capture_record["image"]["stamp_s"])
        found, corners, image = detect_corners(sample_dir / "raw.png")
        row = {
            **pose,
            "accepted": bool(found),
            "failure": None if found else "CHESSBOARD_NOT_DETECTED",
            "image_stamp_s": previous_stamp,
            "image_lidar_delta_s": capture_record["image_lidar_delta_s"],
            "lidar_points": capture_record["lidar"]["finite_points"],
            "board_state": json.loads(
                BOARD_STATE.read_text(encoding="utf-8")
            ),
        }
        if found:
            corners = corners.reshape(-1, 2)
            np.save(sample_dir / "corners_px.npy", corners)
            annotated = cv2.cvtColor(image, cv2.COLOR_GRAY2BGR)
            cv2.drawChessboardCorners(
                annotated, PATTERN, corners.reshape(-1, 1, 2), True
            )
            cv2.imwrite(str(sample_dir / "corners.png"), annotated)
            accepted += 1
        summary["samples"].append(row)
        summary["accepted_count"] = accepted
        summary_path.write_text(
            json.dumps(summary, indent=2) + "\n", encoding="utf-8"
        )
        print(
            f"sample={pose['index']:02d} accepted={found} "
            f"total={accepted} stamp={previous_stamp:.3f}",
            flush=True,
        )
    summary["completed_utc"] = datetime.now(timezone.utc).isoformat()
    summary["accepted_count"] = accepted
    summary["status"] = (
        "EXTRINSIC_DATASET_CAPTURE_PASS"
        if accepted >= 15
        else "EXTRINSIC_DATASET_CAPTURE_INCOMPLETE"
    )
    summary_path.write_text(
        json.dumps(summary, indent=2) + "\n", encoding="utf-8"
    )
    print(json.dumps({key: summary[key] for key in ("status", "accepted_count")}))
    if accepted < 15:
        raise SystemExit(2)


if __name__ == "__main__":
    main()
