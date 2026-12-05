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
    if configured:
        return str(Path(configured).expanduser())
    candidates = [
        str(
            Path.home()
            / "RoboMaster/toolchains/isaac601_lab_beta2p1"
        ),
        str(Path.home() / "isaacsim"),
        str(Path.home() / "IsaacSim"),
        str(Path.home() / "isaac-sim"),
        "/opt/isaac-sim",
    ]
    for value in candidates:
        if not value:
            continue
        path = Path(value)
        if any(candidate.is_file() and os.access(candidate, os.X_OK)
               for candidate in (path / "env/bin/isaacsim", path / "isaac-sim.sh")):
            return str(path)
    return None


def isaac_binary():
    configured = os.environ.get("ISAAC_BIN")
    if configured:
        return str(Path(configured).expanduser())
    root = isaac_root()
    if root:
        for candidate in (Path(root) / "env/bin/isaacsim", Path(root) / "isaac-sim.sh"):
            if candidate.is_file() and os.access(candidate, os.X_OK):
                return str(candidate)
    return None


def main():
    parser = argparse.ArgumentParser()
    discovery = parser.add_mutually_exclusive_group()
    discovery.add_argument("--isaac-root", action="store_true")
    discovery.add_argument("--isaac-bin", action="store_true")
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
    if args.isaac_root or args.isaac_bin:
        value = isaac_root() if args.isaac_root else isaac_binary()
        if value:
            print(value)
        return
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
