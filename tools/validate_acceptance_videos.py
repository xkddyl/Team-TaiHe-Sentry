#!/usr/bin/env python3
"""Decode and validate all final acceptance MP4 files."""

from __future__ import annotations

import json
import re
import subprocess
import tempfile
from datetime import datetime, timezone
from pathlib import Path

import cv2
import numpy as np


GENERATED = Path(__file__).resolve().parents[2]
V014 = GENERATED / "S-ROS-FUSION-01-V014-2/videos"
V015 = GENERATED / "S-ROS-FUSION-01-V015-3/videos"
OUTPUT = GENERATED / "NIGHT_ACCEPTANCE_V014_2_V015/VIDEO_VALIDATION.json"


def duration_seconds(text):
    match = re.search(r"Duration: ([0-9:.]+)", text)
    if not match:
        return None
    hours, minutes, seconds = match.group(1).split(":")
    return int(hours) * 3600 + int(minutes) * 60 + float(seconds)


def validate(path, ffmpeg):
    info = subprocess.run(
        [ffmpeg, "-hide_banner", "-i", str(path)],
        text=True,
        capture_output=True,
        check=False,
    ).stderr
    duration = duration_seconds(info)
    if duration is None:
        return {"status": "FAIL", "error": "duration unavailable"}
    with tempfile.TemporaryDirectory(prefix="video_validator_") as directory:
        frames = []
        for index, fraction in enumerate((0.1, 0.8)):
            output = Path(directory) / f"{index}.png"
            completed = subprocess.run(
                [
                    ffmpeg,
                    "-y",
                    "-ss",
                    f"{duration * fraction:.3f}",
                    "-i",
                    str(path),
                    "-frames:v",
                    "1",
                    str(output),
                ],
                capture_output=True,
                check=False,
            )
            image = cv2.imread(str(output)) if completed.returncode == 0 else None
            frames.append(image)
    if any(frame is None for frame in frames):
        return {"status": "FAIL", "error": "frame decode failure"}
    means = [float(np.mean(frame)) for frame in frames]
    difference = float(
        np.mean(
            np.abs(frames[0].astype(np.float32) - frames[1].astype(np.float32))
        )
    )
    same = bool(np.array_equal(frames[0], frames[1]))
    passed = min(means) > 5.0 and difference > 0.1 and not same
    return {
        "status": "PASS" if passed else "FAIL",
        "duration_s": duration,
        "sample_mean_brightness": means,
        "sample_mean_abs_difference": difference,
        "samples_identical": same,
    }


def main():
    helper_python = V014.parent / ".video_tools/bin/python"
    ffmpeg = subprocess.run(
        [
            str(helper_python),
            "-c",
            "import imageio_ffmpeg; print(imageio_ffmpeg.get_ffmpeg_exe())",
        ],
        text=True,
        capture_output=True,
        check=True,
    ).stdout.strip()
    paths = sorted(V014.glob("*.mp4")) + sorted(V015.glob("*.mp4"))
    paths = [
        path
        for path in paths
        if "FAILED_ATTEMPT" not in path.name
        and "BLANK_INVALID" not in path.name
        and "BEFORE_TF_FIX" not in path.name
        and "ISAAC_ONLY_TIMING_PASS" not in path.name
    ]
    results = {path.name: validate(path, ffmpeg) for path in paths}
    payload = {
        "schema": "NIGHT-ACCEPTANCE-VIDEO-VALIDATION-001",
        "generated_at": datetime.now(timezone.utc).isoformat(),
        "status": (
            "PASS"
            if len(results) == 8
            and all(row["status"] == "PASS" for row in results.values())
            else "FAIL"
        ),
        "videos": results,
    }
    OUTPUT.parent.mkdir(parents=True, exist_ok=True)
    OUTPUT.write_text(
        json.dumps(payload, indent=2) + "\n", encoding="utf-8"
    )
    print(json.dumps(payload))
    if payload["status"] != "PASS":
        raise SystemExit(1)


if __name__ == "__main__":
    main()
