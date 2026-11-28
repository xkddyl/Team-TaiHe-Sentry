#!/usr/bin/env python3
"""Discover and stop only S-ROS-FUSION-01-V015-3 runtime processes."""

from __future__ import annotations

import argparse
import json
import os
import signal
import time
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
RUNTIME = ROOT / "runtime"


def process_rows():
    rows = []
    for proc in Path("/proc").iterdir():
        if not proc.name.isdigit():
            continue
        try:
            argv = [
                value.decode("utf-8", errors="replace")
                for value in (proc / "cmdline").read_bytes().split(b"\0")
                if value
            ]
            cwd_text = os.readlink(proc / "cwd").removesuffix(" (deleted)")
            cwd = Path(cwd_text).resolve()
        except (FileNotFoundError, PermissionError, ProcessLookupError):
            continue
        rows.append(
            {
                "pid": int(proc.name),
                "argv": argv,
                "cwd": str(cwd),
                "command": " ".join(argv),
            }
        )
    return rows


def owned(row):
    if Path(row["cwd"]) != ROOT:
        return False
    argv = row["argv"]
    command = row["command"]
    if not argv:
        return False
    executables = {
        str(base / name)
        for base, names in (
            (
                ROOT / "ros2_ws/install/sentry_fusion/lib/sentry_fusion",
                ("fusion_node", "sync_monitor", "tf_timestamp_bridge"),
            ),
            (
                ROOT / "ros2_ws/install_v014_2/sentry_fusion/lib/sentry_fusion",
                ("fusion_node", "sync_monitor", "tf_timestamp_bridge"),
            ),
            (
                ROOT.parent
                / "S-ROS-FUSION-01/ros2_ws/install_v014/lib/sentry_fusion",
                ("fusion_node", "sync_monitor", "tf_timestamp_bridge"),
            ),
            (
                ROOT / "ros2_ws/install/sentry_slam/lib/sentry_slam",
                ("preprocess", "slam"),
            ),
        )
        for name in names
    }
    for item in argv:
        if item in executables:
            return True
    if argv[0] == "/opt/ros/jazzy/lib/tf2_ros/static_transform_publisher":
        return (
            "--frame-id" in argv
            and argv[argv.index("--frame-id") + 1] == "world"
            and "--child-frame-id" in argv
            and argv[argv.index("--child-frame-id") + 1] == "odom"
        )
    if (
        len(argv) >= 5
        and Path(argv[0]).name == "python3"
        and Path(argv[1]).name == "ros2"
        and argv[2:5] == ["launch", "sentry_fusion", "v013_fusion.launch.py"]
    ):
        return True
    if (
        len(argv) >= 2
        and Path(argv[0]).name == "python3"
        and argv[1] == "tools/v014_watch.py"
    ):
        return True
    if (
        len(argv) >= 2
        and Path(argv[0]).name == "python3"
        and argv[1] == "tools/hold_v015_display.py"
    ):
        return True
    if (
        len(argv) >= 3
        and Path(argv[0]).name == "python3"
        and argv[1] == "tools/gui_link.py"
        and "run-file" in argv
        and "tools/v014_motion_runtime.py" in argv
    ):
        return True
    if (
        Path(argv[0]).name == "rviz2"
        and (
            str(ROOT / "config/S_ROS_FUSION_01_V014_2.rviz") in command
            or "config/S_ROS_FUSION_01_V014_2.rviz" in command
            or str(ROOT / "config/S_ROS_FUSION_01_V015.rviz") in command
            or "config/S_ROS_FUSION_01_V015.rviz" in command
        )
    ):
        return True
    if (
        Path(argv[0]).name == "ros2"
        and "bag" in argv
        and "record" in argv
        and any(str(ROOT / "bags/v014_") in item for item in argv)
    ):
        return True
    return False


def owned_rows():
    return [row for row in process_rows() if owned(row)]


def stop_pids(pids, grace=8.0):
    pids = sorted(set(int(pid) for pid in pids if int(pid) != os.getpid()))
    for pid in pids:
        try:
            os.kill(pid, signal.SIGTERM)
        except ProcessLookupError:
            pass
    deadline = time.monotonic() + grace
    while time.monotonic() < deadline:
        if not any(Path(f"/proc/{pid}").exists() for pid in pids):
            return
        time.sleep(0.1)
    for pid in pids:
        if Path(f"/proc/{pid}").exists():
            try:
                os.kill(pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
    deadline = time.monotonic() + 2.0
    while time.monotonic() < deadline:
        if not any(Path(f"/proc/{pid}").exists() for pid in pids):
            return
        time.sleep(0.1)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("command", choices=("status", "stop-ros", "stop-rviz"))
    args = parser.parse_args()
    rows = owned_rows()
    if args.command == "status":
        print(json.dumps({"root": str(ROOT), "processes": rows}, indent=2))
        return
    if args.command == "stop-ros":
        RUNTIME.mkdir(parents=True, exist_ok=True)
        (RUNTIME / "motion_stop.request").touch()
        time.sleep(0.5)
        selected = [
            row for row in rows if Path(row["argv"][0]).name != "rviz2"
        ]
    else:
        selected = [
            row
            for row in rows
            if row["argv"] and Path(row["argv"][0]).name == "rviz2"
        ]
    stop_pids([row["pid"] for row in selected])
    remaining = [row for row in owned_rows() if row in selected]
    print(
        json.dumps(
            {
                "stopped": selected,
                "remaining_selected": remaining,
            },
            indent=2,
        )
    )
    if remaining:
        raise SystemExit(2)


if __name__ == "__main__":
    main()
