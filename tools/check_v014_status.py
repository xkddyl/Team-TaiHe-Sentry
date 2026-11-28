#!/usr/bin/env python3
"""Report the complete V014 GUI, ROS, RViz and sensor state."""

from __future__ import annotations

import json
import os
import re
import subprocess
import sys
from pathlib import Path


ROOT = Path(
    "/home/xkddyl/RoboMaster/Sentinel/sentryusd/Sentry/Sentry/urdf/"
    "Sentry_fixed_2/mid360_specialist_20261106/generated/"
    "S-ROS-FUSION-01-V015-3"
)
EXPECTED_STAGE = (ROOT / "scenes/Sentry_V014_2_RMUL2027_3V3.usda").resolve()
OUTPUT = ROOT / "runs/v014_status/latest.json"


def run(command, timeout=20):
    try:
        return subprocess.run(
            command,
            cwd=ROOT,
            text=True,
            capture_output=True,
            timeout=timeout,
            check=False,
        )
    except subprocess.TimeoutExpired as exc:
        stdout = exc.stdout or ""
        stderr = (exc.stderr or "") + "\nTIMEOUT"
        if isinstance(stdout, bytes):
            stdout = stdout.decode(errors="replace")
        if isinstance(stderr, bytes):
            stderr = stderr.decode(errors="replace")
        return subprocess.CompletedProcess(
            command,
            returncode=124,
            stdout=stdout,
            stderr=stderr,
        )


def main():
    OUTPUT.parent.mkdir(parents=True, exist_ok=True)
    process_result = run(
        [sys.executable, str(ROOT / "tools/v014_runtime.py"), "status"]
    )
    try:
        processes = json.loads(process_result.stdout)["processes"]
    except (json.JSONDecodeError, KeyError):
        processes = []
    link = run(
        [sys.executable, str(ROOT / "tools/gui_link.py"), "status"]
    )
    combined = link.stdout + "\n" + link.stderr
    start = combined.find("{")
    if start >= 0:
        try:
            output = json.loads(combined[start:]).get("output", "")
            combined = output + "\n" + link.stderr
        except json.JSONDecodeError:
            pass
    stage_match = re.search(r"STAGE:\s*(.+)", combined)
    timeline_match = re.search(r"TIMELINE:\s*(True|False)", combined)
    stage = stage_match.group(1).strip() if stage_match else None
    playing = (
        timeline_match.group(1) == "True" if timeline_match else None
    )
    stage_ok = bool(stage and Path(stage).resolve() == EXPECTED_STAGE)
    gui_pid = next(
        (
            row["pid"]
            for row in processes
            if "launch_gui.sh" in row["command"]
        ),
        None,
    )
    if gui_pid is None:
        port = run(["ss", "-H", "-ltnp"])
        for line in port.stdout.splitlines():
            if "127.0.0.1:8226" in line:
                match = re.search(r"pid=([0-9]+)", line)
                if match:
                    gui_pid = int(match.group(1))
                    break
    motion_bvh = False
    if gui_pid:
        try:
            command = (
                Path(f"/proc/{gui_pid}/cmdline")
                .read_bytes()
                .replace(b"\0", b" ")
                .decode(errors="replace")
            )
            motion_bvh = "--/renderer/raytracingMotion/enabled=true" in command
        except (FileNotFoundError, PermissionError):
            pass
    live_sample_seconds = float(
        os.environ.get("V014_STATUS_SAMPLE_SECONDS", "20")
    )
    probe = run(
        [
            sys.executable,
            str(ROOT / "tools/probe_v014_topics.py"),
            "--seconds",
            str(live_sample_seconds) if playing else "0.8",
        ],
        timeout=max(12.0, live_sample_seconds + 12.0),
    )
    try:
        topics = json.loads(probe.stdout)["topics"]
    except json.JSONDecodeError:
        topics = {}
    node_names = set()
    try:
        node_names = set(
            f"{namespace.rstrip('/')}/{name}"
            for name, namespace in []
        )
        probe_nodes = json.loads(probe.stdout)["nodes"]
        node_names = set(probe_nodes)
    except (json.JSONDecodeError, KeyError):
        pass
    required_nodes = {
        "/sentry_fusion",
        "/sentry_sensor_sync_monitor",
        "/sentry_tf_timestamp_bridge",
        "/v014_motion_runtime",
    }
    ros_state = (
        "RUNNING"
        if required_nodes.issubset(node_names)
        else "ERROR"
        if required_nodes.intersection(node_names)
        else "STOPPED"
    )
    rviz_state = (
        "RUNNING"
        if any("rviz2" in row["command"] for row in processes)
        else "STOPPED"
    )
    core = (
        "/clock",
        "/sentry/joint_states",
        "/sentry/odom",
        "/sentry/control_status",
        "/sentry/camera/image_raw",
        "/sentry/lidar/points",
        "/sentry/imu",
        "/sentry/fusion/colored_points",
        "/sentry/fusion/lidar_projection/image",
        "/sentry/fusion/lidar_projection/stats",
        "/tf",
        "/tf_static",
    )
    samples_ok = all(topics.get(topic, {}).get("samples", 0) > 0 for topic in core)
    publisher_ownership_ok = all(
        topics.get(topic, {}).get("publishers", 0)
        == (5 if topic == "/tf_static" else 1)
        for topic in core
    )
    if gui_pid is None or link.returncode != 0:
        isaac_state = "STOPPED"
    elif not stage_ok or not motion_bvh:
        isaac_state = "ERROR"
    else:
        isaac_state = "RUNNING"
    if isaac_state == "STOPPED":
        overall = "STOPPED"
    elif isaac_state == "ERROR" or ros_state == "ERROR":
        overall = "ERROR"
    elif playing:
        overall = "RUNNING" if samples_ok and publisher_ownership_ok else "ERROR"
    elif ros_state == "RUNNING":
        overall = "READY"
    else:
        overall = "STOPPED"
    result = {
        "schema": "S-ROS-FUSION-01-V015-3-STATUS-001",
        "overall": overall,
        "isaac_sim": {
            "state": isaac_state,
            "pid": gui_pid,
            "stage": stage,
            "stage_matches": stage_ok,
            "motion_bvh_startup": motion_bvh,
            "timeline": (
                "RUNNING"
                if playing
                else "STOPPED"
                if playing is False
                else "UNKNOWN"
            ),
        },
        "ros2": {"state": ros_state, "nodes": sorted(node_names)},
        "rviz2": {"state": rviz_state},
        "topics": topics,
        "samples_expected": bool(playing),
        "samples_observed": samples_ok,
        "sample_window_s": live_sample_seconds if playing else 0.8,
        "publisher_ownership_ok": publisher_ownership_ok,
        "processes": processes,
    }
    OUTPUT.write_text(
        json.dumps(result, indent=2, allow_nan=False) + "\n",
        encoding="utf-8",
    )
    print(
        f"ISAAC_SIM={isaac_state} stageMatch={stage_ok} "
        f"timeline={result['isaac_sim']['timeline']} motionBVH={motion_bvh}"
    )
    print(
        f"ROS2={ros_state} RViz2={rviz_state} "
        f"singlePublishers={publisher_ownership_ok}"
    )
    for topic in core:
        item = topics.get(topic, {})
        print(
            f"  {topic}: publishers={item.get('publishers', 0)} "
            f"samples={item.get('samples', 0)}"
        )
    print(
        f"SENSORS={'RUNNING' if samples_ok and publisher_ownership_ok else 'STOPPED' if not playing else 'ERROR'}"
    )
    print(f"OVERALL={overall}")
    print(f"JSON={OUTPUT}")
    if overall == "ERROR":
        raise SystemExit(1)


if __name__ == "__main__":
    main()
