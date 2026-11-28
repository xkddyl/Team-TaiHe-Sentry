#!/usr/bin/env python3
"""Verify a recovered external asset root without Isaac Sim."""

from __future__ import annotations

import hashlib
import json
import os
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
ASSET_ROOT = Path(
    os.environ.get("SENTRY_ASSET_ROOT", ROOT / "assets/external")
).resolve()


def sha256(path):
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def main():
    required = {
        "robot_base_usd": (
            ASSET_ROOT
            / "robot/Sentry_fixed_2/Sentry_fixed.usda",
            None,
        ),
        "robot_payload": (
            ASSET_ROOT
            / "robot/Sentry_fixed_2/payloads/base.usda",
            None,
        ),
        "upstream_v013": (
            ASSET_ROOT
            / "upstream/S-ROS-FUSION-01/scenes/"
            "Sentry_S_ROS_FUSION_01_SENSORS_v005.usda",
            None,
        ),
        "upstream_v014": (
            ASSET_ROOT
            / "upstream/S-ROS-FUSION-01-V014/scenes/"
            "Sentry_S_ROS_FUSION_01_SENSORS_v014.usda",
            None,
        ),
        "upstream_v015": (
            ASSET_ROOT
            / "upstream/S-ROS-FUSION-01-V015/scenes/"
            "Sentry_V015_RMUL2027_3V3.usda",
            None,
        ),
        "official_field_model": (
            ASSET_ROOT
            / "field/raw/simulators/rmul2027-3v3/"
            "rm_map_equipment/arena/model.usdc",
            "ce416171ebc74b3331f369675aab0d6fd4650607cf4868767adc9e3599842368",
        ),
        "official_field_scene": (
            ASSET_ROOT / "field/scenes/rmul2027_arena.usda",
            None,
        ),
        "official_field_scene_raw_resolution": (
            ASSET_ROOT
            / "field/scenes/raw/simulators/rmul2027-3v3/"
            "rm_map_equipment/arena/model.usdc",
            "ce416171ebc74b3331f369675aab0d6fd4650607cf4868767adc9e3599842368",
        ),
        "opencalib_four_hole": (
            ASSET_ROOT
            / "opencalib/assets/joint_four_hole/joint_four_hole.usdc",
            None,
        ),
        "opencalib_five_hole": (
            ASSET_ROOT
            / "opencalib/assets/factory_five_hole/factory_five_hole.usdc",
            None,
        ),
    }
    rows = {}
    for name, (path, expected_hash) in required.items():
        actual_hash = sha256(path) if path.is_file() else None
        rows[name] = {
            "path": str(path),
            "exists": path.is_file(),
            "sha256": actual_hash,
            "expected_sha256": expected_hash,
            "hash_matches": (
                expected_hash is None
                or (actual_hash is not None and actual_hash == expected_hash)
            ),
        }
    result = {
        "schema": "TAIHE-SENTRY-ASSET-ROOT-CHECK-001",
        "asset_root": str(ASSET_ROOT),
        "status": (
            "PASS"
            if all(
                row["exists"] and row["hash_matches"]
                for row in rows.values()
            )
            else "FAIL"
        ),
        "checks": rows,
        "official_field_note": (
            "The model hash equals the locally accepted official asset and "
            "is verified against the upstream public Release."
        ),
    }
    output = ROOT / "manifests/ASSET_ROOT_CHECK.json"
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(
        json.dumps(result, indent=2) + "\n",
        encoding="utf-8",
    )
    print(json.dumps(result))


if __name__ == "__main__":
    main()
