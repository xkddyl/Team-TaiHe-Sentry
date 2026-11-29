#!/usr/bin/env python3
"""Capture the actual development environment without changing it."""

from __future__ import annotations

import argparse
import getpass
import json
import os
import platform
import subprocess
from datetime import datetime, timezone
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]


def run(command):
    completed = subprocess.run(
        command,
        text=True,
        capture_output=True,
        check=False,
    )
    return completed.stdout.strip()


def isaac_root():
    configured = os.environ.get("ISAAC_SIM_ROOT")
    candidates = [
        configured,
        str(
            Path.home()
            / "RoboMaster/toolchains/isaac601_lab_beta2p1"
        ),
        str(Path.home() / "isaacsim"),
        "/opt/isaac-sim",
    ]
    for value in candidates:
        if not value:
            continue
        path = Path(value)
        if (path / "env/bin/isaacsim").is_file() or (
            path / "isaac-sim.sh"
        ).is_file():
            return str(path)
    return None


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--output",
        type=Path,
        default=ROOT
        / "runs/environment_snapshots"
        / (
            datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
            + f"-{os.getpid()}.json"
        ),
    )
    args = parser.parse_args()
    if args.output.exists():
        raise SystemExit(
            f"refusing to overwrite environment snapshot: {args.output}"
        )
    gpu = run(
        [
            "nvidia-smi",
            "--query-gpu=driver_version,name,memory.total,temperature.gpu,utilization.gpu",
            "--format=csv,noheader,nounits",
        ]
    )
    free_output = run(["free", "-b"]).splitlines()
    payload = {
        "schema": "TAIHE-SENTRY-V016-ENVIRONMENT-SNAPSHOT-001",
        "generated_at": datetime.now(timezone.utc).isoformat(),
        "hostname": platform.node(),
        "username": getpass.getuser(),
        "os": platform.platform(),
        "machine": platform.machine(),
        "python": platform.python_version(),
        "cwd": os.getcwd(),
        "ros_distro_env": os.environ.get("ROS_DISTRO"),
        "ros_domain_id_env": os.environ.get("ROS_DOMAIN_ID"),
        "effective_ros_domain_id": int(os.environ.get("ROS_DOMAIN_ID", "57")),
        "rmw_implementation_env": os.environ.get("RMW_IMPLEMENTATION"),
        "effective_rmw_implementation": os.environ.get(
            "RMW_IMPLEMENTATION", "rmw_fastrtps_cpp"
        ),
        "isaac_sim_root_env": os.environ.get("ISAAC_SIM_ROOT"),
        "effective_isaac_sim_root": isaac_root(),
        "nvidia_smi": gpu,
        "memory_free_output": free_output,
        "git_head": run(["git", "-C", str(ROOT), "rev-parse", "HEAD"]),
        "git_branch": run(
            ["git", "-C", str(ROOT), "branch", "--show-current"]
        ),
        "scope": (
            "Read-only environment inventory; hostname and username are "
            "evidence metadata, not runtime dependencies."
        ),
    }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(
        json.dumps(payload, indent=2) + "\n", encoding="utf-8"
    )
    print(json.dumps(payload, indent=2))


if __name__ == "__main__":
    main()
