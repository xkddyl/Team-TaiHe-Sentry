#!/usr/bin/env python3
"""Update persistent development checkpoint without inventing progress."""

from __future__ import annotations

import argparse
import json
import subprocess
from datetime import datetime, timezone
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
CHECKPOINT = ROOT / "project_memory/CHECKPOINT.json"
QUEUE = ROOT / "project_memory/TASK_QUEUE.json"


def git(*args):
    return subprocess.run(
        ["git", *args],
        cwd=ROOT,
        text=True,
        capture_output=True,
        check=False,
    ).stdout.strip()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--task-id", required=True)
    parser.add_argument("--completed-step", action="append", default=[])
    parser.add_argument("--next-action", required=True)
    parser.add_argument("--status", default="WIP")
    args = parser.parse_args()
    queue = json.loads(QUEUE.read_text(encoding="utf-8"))
    known = {row["id"] for row in queue["tasks"]}
    if args.task_id not in known:
        raise SystemExit(f"Unknown task: {args.task_id}")
    checkpoint = json.loads(CHECKPOINT.read_text(encoding="utf-8"))
    checkpoint.update(
        {
            "updated_at": datetime.now(timezone.utc).isoformat(),
            "git_commit": git("rev-parse", "HEAD") or "UNBORN",
            "git_dirty": bool(git("status", "--porcelain")),
            "task_id": args.task_id,
            "task_status": args.status,
            "next_action": args.next_action,
            "unsynced": bool(git("status", "--porcelain")),
        }
    )
    checkpoint.setdefault("completed_steps", []).extend(
        args.completed_step
    )
    CHECKPOINT.write_text(
        json.dumps(checkpoint, indent=2, ensure_ascii=False) + "\n",
        encoding="utf-8",
    )
    print(json.dumps(checkpoint))


if __name__ == "__main__":
    main()
