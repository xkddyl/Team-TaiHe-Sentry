#!/usr/bin/env python3
"""Measure and validate intentional project shutdown and resource release."""

from __future__ import annotations

import json
import os
import subprocess
import time
from datetime import datetime, timezone
from pathlib import Path

import psutil


ROOT = Path(__file__).resolve().parents[1]
OUTPUT = ROOT / "runs/shutdown_validation"


def gpu():
    result = subprocess.run(
        [
            "nvidia-smi",
            "--query-gpu=memory.used,memory.total,utilization.gpu,temperature.gpu",
            "--format=csv,noheader,nounits",
        ],
        text=True,
        capture_output=True,
        check=False,
    )
    values = [
        float(value.strip())
        for value in result.stdout.strip().split(",")
        if value.strip()
    ]
    return {
        "memory_used_mib": values[0] if len(values) >= 1 else None,
        "memory_total_mib": values[1] if len(values) >= 2 else None,
        "utilization_pct": values[2] if len(values) >= 3 else None,
        "temperature_c": values[3] if len(values) >= 4 else None,
    }


def project_processes():
    rows = []
    root = str(ROOT)
    compute_markers = (
        "isaacsim.exp.full",
        "ros2 launch sentry_fusion",
        "sentry_fusion/fusion_node",
        "sentry_fusion/sync_monitor",
        "sentry_fusion/tf_timestamp_bridge",
        "sentry_slam/slam",
        "sentry_slam/preprocess",
        "tools/v014_watch.py",
        "tools/v014_motion_runtime.py",
        "rviz2 -d config/S_ROS_FUSION_01_V015.rviz",
    )
    for process in psutil.process_iter(["pid", "cmdline"]):
        try:
            if process.pid in {os.getpid(), os.getppid()}:
                continue
            command = " ".join(process.info["cmdline"] or [])
            if root in command and any(
                marker in command for marker in compute_markers
            ):
                rows.append({"pid": process.pid, "command": command})
        except Exception:
            continue
    return rows


def main():
    OUTPUT.mkdir(parents=True, exist_ok=True)
    before = {
        "gpu": gpu(),
        "memory": psutil.virtual_memory()._asdict(),
        "processes": project_processes(),
    }
    stop = subprocess.run(
        [str(ROOT / "scripts/legacy/STOP_V015_2_ALL.sh")],
        cwd=ROOT,
        text=True,
        capture_output=True,
        timeout=120,
        check=False,
    )
    time.sleep(8)
    status = subprocess.run(
        [str(ROOT / "scripts/legacy/CHECK_V015_2_STATUS.sh"), "--json"],
        cwd=ROOT,
        text=True,
        capture_output=True,
        timeout=60,
        check=False,
    )
    try:
        status_payload = json.loads(status.stdout)
    except json.JSONDecodeError:
        status_payload = {"overall": "INVALID_STATUS_OUTPUT", "raw": status.stdout}
    after = {
        "gpu": gpu(),
        "memory": psutil.virtual_memory()._asdict(),
        "processes": project_processes(),
    }
    checks = {
        "stop_command_exit_zero": stop.returncode == 0,
        "status_reports_stopped": status_payload.get("overall") == "STOPPED",
        "no_project_owned_processes": len(after["processes"]) == 0,
        "gpu_resources_released": (
            before["gpu"]["memory_used_mib"] is None
            or after["gpu"]["memory_used_mib"]
            is None
            or after["gpu"]["memory_used_mib"]
            < before["gpu"]["memory_used_mib"]
            or after["gpu"]["memory_used_mib"] <= 512
        ),
    }
    result = {
        "schema": "S-ROS-FUSION-01-V015-3-SHUTDOWN-001",
        "timestamp_utc": datetime.now(timezone.utc).isoformat(),
        "status": (
            "V015_2_SHUTDOWN_AND_RESOURCE_RELEASE_PASS"
            if all(checks.values())
            else "V015_2_SHUTDOWN_AND_RESOURCE_RELEASE_FAIL"
        ),
        "before": before,
        "after": after,
        "stop_stdout": stop.stdout,
        "stop_stderr": stop.stderr,
        "status_result": status_payload,
        "checks": checks,
    }
    (OUTPUT / "RESULT.json").write_text(
        json.dumps(result, indent=2, allow_nan=False) + "\n",
        encoding="utf-8",
    )
    print(json.dumps(result))


if __name__ == "__main__":
    main()
