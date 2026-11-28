#!/usr/bin/env python3
"""Drive real OpenCalib board poses and capture an intrinsic image dataset."""

from __future__ import annotations

import json
import subprocess
import sys
import time
from datetime import datetime, timezone
from pathlib import Path

import cv2
import numpy as np


ROOT = Path(__file__).resolve().parents[1]
OUTPUT = ROOT / "calibration/datasets/intrinsics/session_001"
BOARD_REQUEST = ROOT / "runtime/calibration_board.json"
BOARD_STATE = ROOT / "runs/opencalib_scene/BOARD_STATE.json"
SNAPSHOT = ROOT / "tools/capture_opencalib_snapshot.py"
GUI_LINK = ROOT / "tools/gui_link.py"
GUIDED_PATTERN = (6, 7)
SQUARE_M = 0.1


def build_poses():
    tilts = [
        (0.0, 0.0),
        (10.0, 0.0),
        (-10.0, 0.0),
        (0.0, 10.0),
        (0.0, -10.0),
        (12.0, 8.0),
        (-12.0, -8.0),
        (8.0, -12.0),
    ]
    poses = []
    for index, (x_offset, height) in enumerate(
        (
            (-0.32, 0.95),
            (-0.16, 1.05),
            (0.0, 1.15),
            (0.16, 1.25),
            (0.32, 1.35),
            (-0.28, 1.45),
            (-0.08, 1.55),
            (0.12, 1.05),
            (0.30, 1.20),
            (-0.20, 1.32),
            (0.0, 1.45),
            (0.22, 1.52),
            (-0.12, 0.98),
            (0.08, 1.12),
            (0.26, 1.30),
            (-0.26, 1.40),
            (0.18, 1.58),
            (-0.04, 1.48),
            (0.34, 1.08),
            (-0.34, 1.22),
            (0.0, 1.00),
            (0.10, 1.38),
            (-0.10, 1.18),
            (0.28, 1.48),
            (-0.24, 1.10),
            (0.02, 1.28),
            (-0.30, 1.55),
            (0.32, 1.42),
            (0.0, 1.35),
            (0.20, 0.94),
            (-0.18, 1.50),
            (0.06, 1.22),
        ),
        start=1,
    ):
        roll, pitch = tilts[(index - 1) % len(tilts)]
        yaw_offset = [0.0, 8.0, -8.0, 4.0, -4.0][index % 5]
        poses.append(
            {
                "index": index,
                "position_m": [4.89637 + x_offset, 0.1, 0.0],
                "yaw_deg": -90.0 + yaw_offset,
                "height_m": height,
                "slider_rotation_xyz_deg": [roll, pitch, 0.0],
            }
        )
    return poses


def detect_corners(image_path):
    image = cv2.imread(str(image_path), cv2.IMREAD_GRAYSCALE)
    if image is None:
        raise RuntimeError(f"cannot read {image_path}")
    flags = cv2.CALIB_CB_NORMALIZE_IMAGE | cv2.CALIB_CB_EXHAUSTIVE
    found, corners = cv2.findChessboardCornersSB(image, GUIDED_PATTERN, flags)
    method = "findChessboardCornersSB"
    if not found:
        found, corners = cv2.findChessboardCorners(
            image,
            GUIDED_PATTERN,
            flags
            | cv2.CALIB_CB_ADAPTIVE_THRESH
            | cv2.CALIB_CB_FAST_CHECK,
        )
        method = "findChessboardCorners"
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
    if not found:
        return False, None, image, method
    return True, corners.reshape(-1, 2), image, method


def main():
    OUTPUT.mkdir(parents=True, exist_ok=True)
    summary_path = OUTPUT / "CAPTURE_SUMMARY.json"
    summary = {
        "schema": "S-ROS-FUSION-01-V015-3-INTRINSIC-CAPTURE-001",
        "started_utc": datetime.now(timezone.utc).isoformat(),
        "pattern_inner_corners": list(GUIDED_PATTERN),
        "square_m": SQUARE_M,
        "samples": [],
    }
    previous_stamp = 0.0
    accepted = 0
    for pose in build_poses():
        if accepted >= 32:
            break
        sample_dir = OUTPUT / f"sample_{pose['index']:02d}"
        sample_dir.mkdir(parents=True, exist_ok=True)
        BOARD_REQUEST.write_text(
            json.dumps(
                {
                    "board_id": "intrinsic_100",
                    **{
                        key: value
                        for key, value in pose.items()
                        if key != "index"
                    },
                },
                indent=2,
            )
            + "\n",
            encoding="utf-8",
        )
        set_result = subprocess.run(
            [
                sys.executable,
                str(GUI_LINK),
                "run-file",
                "--file",
                str(ROOT / "tools/set_opencalib_board.py"),
                "--allow-remote-exec",
                "--timeout",
                "120",
            ],
            cwd=ROOT,
            text=True,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            check=False,
            timeout=150,
        )
        (sample_dir / "set_board.log").write_text(
            set_result.stdout, encoding="utf-8"
        )
        if set_result.returncode != 0:
            row = {
                **pose,
                "accepted": False,
                "failure": "SET_BOARD_FAILED",
            }
            summary["samples"].append(row)
            summary_path.write_text(
                json.dumps(summary, indent=2) + "\n", encoding="utf-8"
            )
            continue

        time.sleep(1.8)
        command = [
            sys.executable,
            str(SNAPSHOT),
            "--output",
            str(sample_dir),
            "--timeout",
            "35",
            "--min-stamp",
            f"{previous_stamp:.9f}",
        ]
        capture = subprocess.run(
            command,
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
            row = {
                **pose,
                "accepted": False,
                "failure": "SNAPSHOT_FAILED",
            }
            summary["samples"].append(row)
            summary_path.write_text(
                json.dumps(summary, indent=2) + "\n", encoding="utf-8"
            )
            continue
        capture_record = json.loads(
            (sample_dir / "capture.json").read_text(encoding="utf-8")
        )
        previous_stamp = float(capture_record["image"]["stamp_s"])
        detected, corners, image, method = detect_corners(
            sample_dir / "raw.png"
        )
        board_state = json.loads(BOARD_STATE.read_text(encoding="utf-8"))
        row = {
            **pose,
            "accepted": bool(detected),
            "failure": None if detected else "CHESSBOARD_NOT_DETECTED",
            "detection_method": method,
            "image_stamp_s": previous_stamp,
            "image_lidar_delta_s": capture_record["image_lidar_delta_s"],
            "board_state": board_state,
        }
        if detected:
            np.save(sample_dir / "corners_px.npy", corners)
            visual = cv2.cvtColor(image, cv2.COLOR_GRAY2BGR)
            cv2.drawChessboardCorners(
                visual, GUIDED_PATTERN, corners.reshape(-1, 1, 2), True
            )
            cv2.imwrite(str(sample_dir / "corners.png"), visual)
            row["corner_min_px"] = corners.min(axis=0).tolist()
            row["corner_max_px"] = corners.max(axis=0).tolist()
            accepted += 1
        summary["samples"].append(row)
        summary["accepted_count"] = accepted
        summary_path.write_text(
            json.dumps(summary, indent=2) + "\n", encoding="utf-8"
        )
        print(
            f"sample={pose['index']:02d} accepted={detected} "
            f"total={accepted} stamp={previous_stamp:.3f}",
            flush=True,
        )
        if accepted >= 32:
            break
    summary["completed_utc"] = datetime.now(timezone.utc).isoformat()
    summary["accepted_count"] = accepted
    summary["target_accepted_count"] = 30
    summary["status"] = (
        "INTRINSIC_DATASET_CAPTURE_PASS"
        if accepted >= 30
        else "INTRINSIC_DATASET_CAPTURE_INCOMPLETE"
    )
    summary_path.write_text(
        json.dumps(summary, indent=2) + "\n", encoding="utf-8"
    )
    print(json.dumps({key: summary[key] for key in ("status", "accepted_count")}))
    if accepted < 30:
        raise SystemExit(2)


if __name__ == "__main__":
    main()
