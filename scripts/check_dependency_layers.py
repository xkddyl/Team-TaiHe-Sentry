#!/usr/bin/env python3
"""Validate system, ROS, Python and workspace dependency layers."""

from __future__ import annotations

import argparse
import importlib
import json
import os
import shutil
import subprocess
import sys
from datetime import datetime, timezone
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
DEFAULT_LOCK = ROOT / "manifests/V016_DEPENDENCY_LOCK.json"
DEFAULT_OUTPUT = ROOT / "runs/v016_overnight/DEPENDENCY_LAYER_CHECK.json"


def command_version(command):
    executable = shutil.which(command)
    return {"command": command, "found": executable is not None, "path": executable}


def parse_requirements(path):
    result = {}
    for raw in Path(path).read_text(encoding="utf-8").splitlines():
        line = raw.strip()
        if not line or line.startswith("#"):
            continue
        if "==" not in line:
            raise ValueError(f"unbounded Python requirement: {line}")
        name, version = line.split("==", 1)
        result[name] = version
    return result


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--lock", type=Path, default=DEFAULT_LOCK)
    parser.add_argument("--output", type=Path, default=DEFAULT_OUTPUT)
    args = parser.parse_args()
    lock = json.loads(args.lock.read_text(encoding="utf-8"))
    requirements = parse_requirements(ROOT / "requirements.lock")
    checks = {
        "system": {},
        "python": {},
        "ros": {},
        "workspace": {},
        "optional": {},
    }
    for command in (
        "git",
        "gh",
        "git-lfs",
        "colcon",
        "cmake",
        "gcc",
        "rsync",
        "zstd",
        "unzip",
    ):
        checks["system"][command] = command_version(command)
    checks["optional"]["ffmpeg"] = command_version("ffmpeg")

    expected_python = str(lock["operating_system"]["python"])
    checks["system"]["python"] = {
        "expected": expected_python,
        "actual": platform_python(),
        "matches": platform_python().startswith(
            ".".join(expected_python.split(".")[:2])
        ),
    }
    module_alias = {"PyYAML": "yaml", "opencv": "cv2"}
    expected_modules = dict(lock["python_system_packages"])
    for name, expected in expected_modules.items():
        module_name = module_alias.get(name, name)
        try:
            module = importlib.import_module(module_name)
            actual = getattr(module, "__version__", "NO_VERSION")
        except Exception as exc:
            actual = f"IMPORT_ERROR:{exc}"
        checks["python"][name] = {
            "expected": expected["version"],
            "actual": actual,
            "matches": str(actual) == str(expected["version"]),
        }
    for name, version in requirements.items():
        module_name = module_alias.get(name, name)
        try:
            module = importlib.import_module(module_name)
            actual = getattr(module, "__version__", "NO_VERSION")
        except Exception as exc:
            actual = f"IMPORT_ERROR:{exc}"
        checks["python"].setdefault(
            name,
            {
                "expected": version,
                "actual": actual,
                "matches": str(actual) == str(version),
            },
        )

    for package in lock["ros"]["packages"]:
        ros2 = shutil.which("ros2") or "/opt/ros/jazzy/bin/ros2"
        if not Path(ros2).is_file():
            checks["ros"][package] = {
                "found": False,
                "prefix": None,
                "error": "ros2 command not found",
            }
            continue
        completed = subprocess.run(
            [ros2, "pkg", "prefix", package],
            check=False,
            text=True,
            capture_output=True,
        )
        checks["ros"][package] = {
            "found": completed.returncode == 0,
            "prefix": completed.stdout.strip() or None,
            "error": completed.stderr.strip() or None,
        }
    for package_xml in (
        ROOT / "ros2_ws/src/sentry_slam/package.xml",
        ROOT / "ros2_ws/src/sentry_fusion/package.xml",
    ):
        checks["workspace"][str(package_xml.relative_to(ROOT))] = {
            "exists": package_xml.is_file()
        }
    isaac_root = Path(
        os.environ.get(
            "ISAAC_SIM_ROOT",
            str(
                Path.home()
                / "RoboMaster/toolchains/isaac601_lab_beta2p1"
            ),
        )
    )
    checks["workspace"]["isaac_sim"] = {
        "root": str(isaac_root),
        "found": isaac_root.is_dir(),
        "binary_found": (
            (isaac_root / "env/bin/isaacsim").is_file()
            or (isaac_root / "isaac-sim.sh").is_file()
        ),
    }

    hard_failures = []
    for layer in ("system", "python", "ros", "workspace"):
        for name, row in checks[layer].items():
            if name == "ffmpeg":
                continue
            if layer == "python" and not row.get("matches", False):
                hard_failures.append(f"{layer}.{name}")
            elif layer == "system" and not (
                row.get("found", row.get("matches", False))
            ):
                hard_failures.append(f"{layer}.{name}")
            elif layer in {"ros", "workspace"} and not (
                row.get("found", row.get("exists", False))
            ):
                hard_failures.append(f"{layer}.{name}")
            elif layer == "workspace" and name == "isaac_sim" and not row.get(
                "binary_found", False
            ):
                hard_failures.append(f"{layer}.{name}.binary")
    optional_missing = [
        f"optional.{name}"
        for name, row in checks["optional"].items()
        if not row["found"]
    ]
    status = (
        "PASS"
        if not hard_failures and not optional_missing
        else "PASS_WITH_LIMITS"
        if not hard_failures
        else "FAIL"
    )
    payload = {
        "schema": "TAIHE-SENTRY-V016-DEPENDENCY-LAYER-CHECK-001",
        "generated_at": datetime.now(timezone.utc).isoformat(),
        "status": status,
        "hard_failures": hard_failures,
        "optional_missing": optional_missing,
        "checks": checks,
        "lock": str(args.lock),
    }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(payload, indent=2))
    raise SystemExit(0 if not hard_failures else 1)


def platform_python():
    return f"{sys.version_info.major}.{sys.version_info.minor}.{sys.version_info.micro}"


if __name__ == "__main__":
    main()
