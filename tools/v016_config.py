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
ENV_PATTERN = re.compile(r"\$\{([A-Za-z_][A-Za-z0-9_]*)(?::-([^}]*))?\}")
REQUIRED_LAYERS = {
    "simulation_assets",
    "hardware_abstraction",
    "algorithms",
    "runtime_safety",
    "experiment_management",
    "quality",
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
    if config.get("schema") != "TAIHE-SENTRY-V016-PROJECT-CONFIG-001":
        errors.append("unsupported schema")
    if config.get("classification") == "MENTOR_ACCEPTED":
        errors.append("development configuration cannot claim mentor acceptance")
    layers = config.get("layers", {})
    if not isinstance(layers, dict):
        errors.append("layers must be a mapping")
        layers = {}
    missing_layers = sorted(REQUIRED_LAYERS - set(layers))
    if missing_layers:
        errors.append(f"missing layers: {missing_layers}")
    raw = json.dumps(config)
    if "/home/xkddyl" in raw:
        errors.append("active V016 config contains original-host absolute path")
    profiles = config.get("runtime_profiles", {})
    for name, profile in profiles.items():
        if profile.get("ground_truth_estimator_input") is not False:
            errors.append(f"{name} allows Ground Truth estimator input")
    return errors


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", type=Path, default=DEFAULT_CONFIG)
    parser.add_argument(
        "--output",
        type=Path,
        default=ROOT / "runs/v016_overnight/EFFECTIVE_CONFIG.json",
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
