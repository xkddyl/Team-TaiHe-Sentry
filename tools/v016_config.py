#!/usr/bin/env python3
"""Load and validate the V016 project configuration contract."""

from __future__ import annotations

import argparse
import json
import os
import re
from datetime import datetime, timezone
from pathlib import Path

import yaml


ROOT = Path(__file__).resolve().parents[1]
DEFAULT_CONFIG = ROOT / "config/v016_project.yaml"
DEFAULT_OUTPUT = (
    ROOT
    / "runs/config_checks"
    / (
        datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
        + f"-{os.getpid()}.json"
    )
)
ENV_PATTERN = re.compile(r"\$\{([A-Za-z_][A-Za-z0-9_]*)(?::-([^}]*))?\}")
REQUIRED_LAYERS = {
    "simulation_assets",
    "hardware_abstraction",
    "algorithms",
    "runtime_safety",
    "experiment_management",
    "quality",
}
REQUIRED_PATHS = {
    "project_root",
    "asset_root",
    "map_root",
    "run_root",
    "report_root",
}
REQUIRED_PROFILES = {
    "headless_mapping",
    "headless_fusion",
    "gui_inspection",
}
PROFILE_FIELDS = {
    "isaac_gui",
    "camera_render",
    "fusion",
    "rviz",
    "ground_truth_estimator_input",
}
REQUIRED_POLICY_CATEGORIES = {
    "retain",
    "adapt",
    "future_replace",
    "frozen",
}
REQUIRED_SAFETY_FLAGS = {
    "nonfinite_values_fault_stop",
    "sim_time_discontinuity_fault_stop",
    "missing_stop_evidence_is_failure",
    "long_distance_motion_requires_human_review",
}
ALLOWED_CLASSIFICATIONS = {
    "DEVELOPMENT",
    "NOT_MENTOR_ACCEPTED",
}


def expand(value):
    if isinstance(value, str):
        return ENV_PATTERN.sub(
            lambda match: os.environ.get(
                match.group(1),
                match.group(2) if match.group(2) is not None else "",
            ),
            value,
        )
    if isinstance(value, list):
        return [expand(item) for item in value]
    if isinstance(value, dict):
        return {key: expand(item) for key, item in value.items()}
    return value


def validate(config):
    errors = []
    if not isinstance(config, dict):
        return ["configuration root must be a mapping"]
    if config.get("schema") != "TAIHE-SENTRY-V016-PROJECT-CONFIG-001":
        errors.append("unsupported schema")
    if not isinstance(config.get("version"), str) or not config["version"]:
        errors.append("version must be a non-empty string")
    classification = config.get("classification")
    if classification not in ALLOWED_CLASSIFICATIONS:
        errors.append(
            "classification must be DEVELOPMENT or NOT_MENTOR_ACCEPTED"
        )
    paths = config.get("paths")
    if not isinstance(paths, dict):
        errors.append("paths must be a mapping")
        paths = {}
    for name in sorted(REQUIRED_PATHS - set(paths)):
        errors.append(f"missing path: {name}")
    for name in sorted(REQUIRED_PATHS & set(paths)):
        if not isinstance(paths[name], str) or not paths[name]:
            errors.append(f"paths.{name} must be a non-empty string")
    layers = config.get("layers", {})
    if not isinstance(layers, dict):
        errors.append("layers must be a mapping")
        layers = {}
    missing_layers = sorted(REQUIRED_LAYERS - set(layers))
    if missing_layers:
        errors.append(f"missing layers: {missing_layers}")
    for name in sorted(REQUIRED_LAYERS & set(layers)):
        layer = layers[name]
        if not isinstance(layer, dict):
            errors.append(f"{name} layer must be a mapping")
            continue
        packages = layer.get("packages")
        if (
            not isinstance(packages, list)
            or not packages
            or not all(isinstance(item, str) and item for item in packages)
        ):
            errors.append(f"{name} packages must be a non-empty string list")
        if not isinstance(layer.get("owner"), str) or not layer["owner"]:
            errors.append(f"{name} owner must be a non-empty string")
    raw = json.dumps(config)
    if "/home/xkddyl" in raw:
        errors.append("active V016 config contains original-host absolute path")
    profiles = config.get("runtime_profiles", {})
    if not isinstance(profiles, dict):
        errors.append("runtime_profiles must be a mapping")
        profiles = {}
    missing_profiles = sorted(REQUIRED_PROFILES - set(profiles))
    if missing_profiles:
        errors.append(f"missing runtime profiles: {missing_profiles}")
    unexpected_profiles = sorted(set(profiles) - REQUIRED_PROFILES)
    if unexpected_profiles:
        errors.append(f"unexpected runtime profiles: {unexpected_profiles}")
    for name, profile in profiles.items():
        if not isinstance(profile, dict):
            errors.append(f"{name} runtime profile must be a mapping")
            continue
        if set(profile) != PROFILE_FIELDS:
            errors.append(f"{name} runtime profile fields are incomplete")
        present_typed_fields = PROFILE_FIELDS & set(profile)
        if not all(
            isinstance(profile[field], bool) for field in present_typed_fields
        ):
            errors.append(f"{name} runtime profile fields must be boolean")
        if profile.get("ground_truth_estimator_input") is not False:
            errors.append(f"{name} allows Ground Truth estimator input")
    mapping = profiles.get("headless_mapping")
    if isinstance(mapping, dict):
        for field in ("isaac_gui", "camera_render", "fusion", "rviz"):
            if mapping.get(field) is not False:
                errors.append(
                    f"headless_mapping {field} must be false"
                )
    policy = config.get("module_policy")
    if not isinstance(policy, dict):
        errors.append("module_policy must be a mapping")
    else:
        missing_categories = sorted(
            REQUIRED_POLICY_CATEGORIES - set(policy)
        )
        if missing_categories:
            errors.append(
                f"module_policy missing categories: {missing_categories}"
            )
        for name in sorted(REQUIRED_POLICY_CATEGORIES & set(policy)):
            if not isinstance(policy[name], dict) or not policy[name]:
                errors.append(
                    f"module_policy.{name} must be a non-empty mapping"
                )
    safety = config.get("safety")
    if not isinstance(safety, dict):
        errors.append("safety must be a mapping")
        safety = {}
    for name in sorted(REQUIRED_SAFETY_FLAGS):
        if safety.get(name) is not True:
            errors.append(f"safety.{name} must be true")
    return errors


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", type=Path, default=DEFAULT_CONFIG)
    parser.add_argument(
        "--output",
        type=Path,
        default=DEFAULT_OUTPUT,
    )
    args = parser.parse_args()
    config = expand(yaml.safe_load(args.config.read_text(encoding="utf-8")))
    errors = validate(config)
    payload = {
        "schema": "TAIHE-SENTRY-V016-EFFECTIVE-CONFIG-001",
        "generated_at": datetime.now(timezone.utc).isoformat(),
        "status": "PASS" if not errors else "FAIL",
        "errors": errors,
        "source": str(args.config),
        "config": config,
    }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(payload, indent=2))
    raise SystemExit(0 if not errors else 1)


if __name__ == "__main__":
    main()
