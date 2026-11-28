#!/usr/bin/env python3
"""Start one fresh in-Kit motion runtime for each V014 Play epoch."""

from __future__ import annotations

import json
import os
import signal
import subprocess
import sys
import time
from datetime import datetime, timezone
from pathlib import Path

import rclpy
from rosgraph_msgs.msg import Clock


ROOT = Path(__file__).resolve().parents[1]
RUNTIME = ROOT / "runtime"
RUNS = ROOT / "runs/v014_watch"
STOP_REQUEST = RUNTIME / "motion_stop.request"
GUI_LINK = ROOT / "tools/gui_link.py"
MOTION_SCRIPT = ROOT / "tools/v014_motion_runtime.py"


def terminate_process(process, grace=12.0):
    if process is None or process.poll() is not None:
        return
    try:
        os.killpg(process.pid, signal.SIGTERM)
    except ProcessLookupError:
        return
    deadline = time.monotonic() + grace
    while time.monotonic() < deadline and process.poll() is None:
        time.sleep(0.1)
    if process.poll() is None:
        try:
            os.killpg(process.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass


def write_status(payload):
    RUNS.mkdir(parents=True, exist_ok=True)
    (RUNS / "WATCHDOG_STATUS.json").write_text(
        json.dumps(payload, indent=2) + "\n",
        encoding="utf-8",
    )


def main():
    RUNS.mkdir(parents=True, exist_ok=True)
    RUNTIME.mkdir(parents=True, exist_ok=True)
    child = None
    child_log = None
    restart_times = []
    started_at = datetime.now(timezone.utc).isoformat()
    last_error = None
    last_clock_wall = None

    rclpy.init(args=None)
    node = rclpy.create_node("v014_play_epoch_watcher")

    def clock_callback(_message):
        nonlocal last_clock_wall
        last_clock_wall = time.monotonic()

    node.create_subscription(Clock, "/clock", clock_callback, 20)

    def stop_child():
        nonlocal child, child_log
        if child is None:
            return
        STOP_REQUEST.touch()
        try:
            child.wait(timeout=15)
        except subprocess.TimeoutExpired:
            terminate_process(child)
            child.wait(timeout=5)
        child = None
        child_log = None
        STOP_REQUEST.unlink(missing_ok=True)

    def signal_handler(_signum, _frame):
        stop_child()
        raise SystemExit(0)

    signal.signal(signal.SIGTERM, signal_handler)
    signal.signal(signal.SIGINT, signal_handler)

    try:
        while True:
            rclpy.spin_once(node, timeout_sec=0.2)
            playing = (
                last_clock_wall is not None
                and time.monotonic() - last_clock_wall < 1.0
            )
            if not playing:
                if child is not None:
                    stop_child()
                write_status(
                    {
                        "state": "READY_TIMELINE_STOPPED",
                        "started_utc": started_at,
                        "child_pid": None,
                        "last_error": last_error,
                    }
                )
                time.sleep(0.1)
                continue
            if child is None or child.poll() is not None:
                if child is not None:
                    return_code = child.poll()
                    if return_code not in (0, None):
                        restart_times.append(time.monotonic())
                        last_error = f"motion runtime exited with {return_code}"
                    child = None
                now = time.monotonic()
                restart_times = [item for item in restart_times if now - item < 60]
                if len(restart_times) >= 5:
                    write_status(
                        {
                            "state": "ERROR",
                            "started_utc": started_at,
                            "child_pid": None,
                            "last_error": (
                                "five motion runtime failures within 60 seconds: "
                                + str(last_error)
                            ),
                        }
                    )
                    return
                time.sleep(1.0)
                timestamp = datetime.now(timezone.utc).strftime(
                    "%Y%m%dT%H%M%SZ"
                )
                child_log = RUNS / f"motion_{timestamp}_{os.getpid()}.log"
                output = child_log.open("w", encoding="utf-8")
                child = subprocess.Popen(
                    [
                        sys.executable,
                        str(GUI_LINK),
                        "run-file",
                        "--file",
                        str(MOTION_SCRIPT),
                        "--allow-remote-exec",
                        "--timeout",
                        "86400",
                    ],
                    cwd=ROOT,
                    stdout=output,
                    stderr=subprocess.STDOUT,
                    start_new_session=True,
                )
                output.close()
            write_status(
                {
                    "state": (
                        "RUNNING"
                        if child is not None and child.poll() is None
                        else "STARTING"
                    ),
                    "started_utc": started_at,
                    "child_pid": child.pid if child else None,
                    "child_log": str(child_log) if child_log else None,
                    "last_error": last_error,
                }
            )
            time.sleep(0.1)
    finally:
        stop_child()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        write_status(
            {
                "state": "STOPPED",
                "started_utc": started_at,
                "stopped_utc": datetime.now(timezone.utc).isoformat(),
                "child_pid": None,
                "last_error": last_error,
            }
        )


if __name__ == "__main__":
    main()
