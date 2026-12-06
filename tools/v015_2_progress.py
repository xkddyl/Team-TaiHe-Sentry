#!/usr/bin/env python3
"""Update the V015.2 unattended-development checkpoint."""

from __future__ import annotations

import argparse
import json
import shutil
from datetime import datetime, timezone
from pathlib import Path

import psutil


ROOT = Path(__file__).resolve().parents[1]
PROGRESS = ROOT / "docs/history/root_handoff/NIGHT_RUN_PROGRESS.json"


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--stage")
    parser.add_argument("--overall")
    parser.add_argument("--last-success")
    parser.add_argument("--current-failure")
    parser.add_argument("--task", action="append", default=[])
    parser.add_argument("--completed", action="append", default=[])
    parser.add_argument("--running", action="append", default=[])
    parser.add_argument("--clear-running", action="store_true")
    args = parser.parse_args()
    if PROGRESS.is_file():
        payload = json.loads(PROGRESS.read_text(encoding="utf-8"))
    else:
        payload = {
            "schema": "S-ROS-FUSION-01-V015-3-NIGHT-RUN-PROGRESS-001",
            "version": "V015.2",
            "tasks": {},
            "completed": [],
            "running": [],
            "repair_attempts": {},
        }
    payload["updated_at"] = datetime.now(timezone.utc).isoformat()
    if args.stage:
        payload["current_stage"] = args.stage
    if args.overall:
        payload["overall"] = args.overall
    if args.last_success:
        payload["last_successful_checkpoint"] = args.last_success
    payload["current_failure"] = args.current_failure
    for item in args.task:
        name, status = item.split("=", 1)
        payload.setdefault("tasks", {})[name] = status
    for item in args.completed:
        if item not in payload.setdefault("completed", []):
            payload["completed"].append(item)
    if args.clear_running:
        payload["running"] = []
    elif args.running:
        payload["running"] = args.running
    disk = shutil.disk_usage(ROOT)
    payload["resource"] = {
        "disk_free_bytes": disk.free,
        "disk_total_bytes": disk.total,
        "system_available_memory_bytes": psutil.virtual_memory().available,
    }
    PROGRESS.write_text(
        json.dumps(payload, indent=2, allow_nan=False) + "\n",
        encoding="utf-8",
    )
    print(json.dumps(payload))


if __name__ == "__main__":
    main()
