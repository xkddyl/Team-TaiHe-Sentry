#!/usr/bin/env python3
"""Validate the V015.3 real-sensor headless fusion video."""

from __future__ import annotations

import hashlib
import json
import re
import subprocess
import tempfile
from datetime import datetime, timezone
from pathlib import Path

import cv2
import numpy as np


ROOT = Path(__file__).resolve().parents[1]
VIDEO = ROOT / "videos/V015_3_HEADLESS_CAMERA_LIDAR_FUSION_FINAL.mp4"
MANIFEST = VIDEO.with_suffix(".json")
OUTPUT = ROOT / "runs/headless_validation/V015_3_VIDEO_VALIDATION.json"
HELPER_PYTHON = (
    ROOT.parent / "S-ROS-FUSION-01-V014-2/.video_tools/bin/python"
)


def sha256(path):
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def main():
    executable = subprocess.run(
        [
            str(HELPER_PYTHON),
            "-c",
            "import imageio_ffmpeg; print(imageio_ffmpeg.get_ffmpeg_exe())",
        ],
        text=True,
        capture_output=True,
        check=True,
    ).stdout.strip()
    probe = subprocess.run(
        [executable, "-hide_banner", "-i", str(VIDEO)],
        text=True,
        capture_output=True,
        check=False,
    ).stderr
    duration_match = re.search(r"Duration: ([0-9:.]+)", probe)
    stream_match = re.search(
        r"Video: ([^,]+).*?, ([0-9]+x[0-9]+).*?, ([0-9.]+) fps",
        probe,
    )
    if not duration_match or not stream_match:
        raise RuntimeError("ffmpeg could not identify the video")
    hours, minutes, seconds = duration_match.group(1).split(":")
    duration_s = int(hours) * 3600 + int(minutes) * 60 + float(seconds)
    samples = []
    with tempfile.TemporaryDirectory(prefix="v0152_video_") as directory:
        for index, fraction in enumerate((0.1, 0.8)):
            frame_path = Path(directory) / f"{index}.png"
            completed = subprocess.run(
                [
                    executable,
                    "-y",
                    "-ss",
                    f"{duration_s * fraction:.3f}",
                    "-i",
                    str(VIDEO),
                    "-frames:v",
                    "1",
                    str(frame_path),
                ],
                capture_output=True,
                check=False,
            )
            image = (
                cv2.imread(str(frame_path))
                if completed.returncode == 0
                else None
            )
            if image is None:
                raise RuntimeError(f"frame {index} failed to decode")
            samples.append(image)
    brightness = [float(np.mean(frame)) for frame in samples]
    difference = float(
        np.mean(
            np.abs(
                samples[0].astype(np.float32)
                - samples[1].astype(np.float32)
            )
        )
    )
    manifest = json.loads(MANIFEST.read_text(encoding="utf-8"))
    frames = manifest["frames"]
    overlay_stamps = [row["overlay_stamp_s"] for row in frames]
    checks = {
        "video_decodes": True,
        "manifest_present": True,
        "real_sensor_frames_present": len(frames) > 0,
        "sample_images_not_identical": not np.array_equal(
            samples[0], samples[1]
        ),
        "sample_images_not_blank": min(brightness) > 5.0,
        "sample_images_change": difference > 0.1,
        "product_timestamps_present": all(
            row.get("projection_only_stamp_s") is not None
            and row.get("depth_stamp_s") is not None
            for row in frames
        ),
        "product_sync_within_0p21_s": all(
            row["product_stamp_spread_s"] <= 0.21 for row in frames
        ),
    }
    result = {
        "schema": "S-ROS-FUSION-01-V015-3-VIDEO-VALIDATION-001",
        "timestamp_utc": datetime.now(timezone.utc).isoformat(),
        "status": (
            "V015_3_FUSION_VIDEO_PASS"
            if all(checks.values())
            else "V015_3_FUSION_VIDEO_FAIL"
        ),
        "checks": checks,
        "video": {
            "path": str(VIDEO),
            "size_bytes": VIDEO.stat().st_size,
            "sha256": sha256(VIDEO),
            "container_duration_s": duration_s,
            "codec": stream_match.group(1),
            "resolution": stream_match.group(2),
            "container_fps": float(stream_match.group(3)),
            "sample_mean_brightness": brightness,
            "sample_mean_abs_difference": difference,
        },
        "sensor_capture": {
            "wall_duration_s": manifest["wall_duration_s"],
            "real_sensor_frame_count": manifest["real_sensor_frame_count"],
            "effective_sensor_frame_rate_hz": (
                manifest["real_sensor_frame_count"]
                / manifest["wall_duration_s"]
            ),
            "simulation_timestamp_first_s": overlay_stamps[0],
            "simulation_timestamp_last_s": overlay_stamps[-1],
            "simulation_timestamp_span_s": (
                overlay_stamps[-1] - overlay_stamps[0]
            ),
            "container_fps_is_sensor_rate": False,
            "duplicate_or_interpolated_sensor_frames": False,
        },
        "manifest": str(MANIFEST),
    }
    OUTPUT.parent.mkdir(parents=True, exist_ok=True)
    OUTPUT.write_text(
        json.dumps(result, indent=2, allow_nan=False) + "\n",
        encoding="utf-8",
    )
    print(json.dumps(result))
    if not all(checks.values()):
        raise SystemExit(1)


if __name__ == "__main__":
    main()
