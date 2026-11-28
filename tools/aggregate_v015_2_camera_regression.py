#!/usr/bin/env python3
"""Aggregate the 3 cold-start, 5 Stop/Play and 3 ROS-restart probes."""

from __future__ import annotations

import csv
import json
from datetime import datetime, timezone
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
SOURCE = ROOT / "runs/camera_performance"
OUTPUT = ROOT / "runs/camera_performance"
EVALUATION = ROOT / "evaluation"
LABELS = (
    *(f"cold_start_{index}" for index in range(1, 4)),
    *(f"stop_play_{index}" for index in range(1, 6)),
    *(f"ros_restart_{index}" for index in range(1, 4)),
)


def main():
    rows = []
    missing = []
    for label in LABELS:
        path = SOURCE / f"{label}.json"
        if not path.is_file():
            missing.append(label)
            continue
        data = json.loads(path.read_text(encoding="utf-8"))
        topics = data.get("topics", {})
        rows.append(
            {
                "label": label,
                "category": label.rsplit("_", 1)[0],
                "status": data.get("status"),
                "duration_wall_s": data.get("duration_wall_s"),
                "camera_new_frame_hz": topics.get("camera", {}).get(
                    "new_frame_hz_wall"
                ),
                "camera_callback_hz": topics.get("camera", {}).get(
                    "callback_hz_wall"
                ),
                "overlay_new_frame_hz": topics.get("overlay", {}).get(
                    "new_frame_hz_wall"
                ),
                "fusion_stats_hz": topics.get("stats", {}).get(
                    "callback_hz_wall"
                ),
                "camera_max_gap_s": topics.get("camera", {}).get(
                    "max_wall_gap_s"
                ),
                "five_hz_pass": data.get("checks", {}).get(
                    "five_hz_new_image_target", False
                ),
            }
        )
    EVALUATION.mkdir(parents=True, exist_ok=True)
    csv_path = EVALUATION / "camera_throughput.csv"
    with csv_path.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)
    camera_hz = [
        row["camera_new_frame_hz"]
        for row in rows
        if row["camera_new_frame_hz"] is not None
    ]
    checks = {
        "all_3_cold_starts_complete": all(
            any(row["label"] == label for row in rows)
            for label in LABELS[:3]
        ),
        "all_5_stop_play_complete": all(
            any(row["label"] == label for row in rows)
            for label in LABELS[3:8]
        ),
        "all_3_ros_restarts_complete": all(
            any(row["label"] == label for row in rows)
            for label in LABELS[8:]
        ),
        "all_probes_have_unique_camera_frames": all(
            row["camera_new_frame_hz"] > 0 for row in rows
        ),
        "five_hz_on_every_probe": all(row["five_hz_pass"] for row in rows),
    }
    result = {
        "schema": "S-ROS-FUSION-01-V015-3-CAMERA-REGRESSION-001",
        "timestamp_utc": datetime.now(timezone.utc).isoformat(),
        "status": (
            "V015_2_CAMERA_REGRESSION_PASS"
            if all(checks.values())
            else "V015_2_CAMERA_REGRESSION_FAIL"
        ),
        "expected_probe_count": len(LABELS),
        "completed_probe_count": len(rows),
        "missing_labels": missing,
        "camera_new_frame_hz": {
            "minimum": min(camera_hz),
            "mean": sum(camera_hz) / len(camera_hz),
            "maximum": max(camera_hz),
        },
        "checks": checks,
        "rows": rows,
        "limitation": (
            "Wall-clock rates are measured from unique Image header stamps. "
            "CameraInfo callbacks and repeated reused frames are not counted."
        ),
    }
    (OUTPUT / "REGRESSION_RESULT.json").write_text(
        json.dumps(result, indent=2, allow_nan=False) + "\n",
        encoding="utf-8",
    )
    print(json.dumps(result))
    if not all(checks.values()):
        raise SystemExit(1)


if __name__ == "__main__":
    main()
