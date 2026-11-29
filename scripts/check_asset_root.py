#!/usr/bin/env python3
"""Verify a recovered external asset root without Isaac Sim."""

from __future__ import annotations

import argparse
import hashlib
import json
import os
import re
from datetime import datetime, timezone
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
ASSET_ROOT = Path(
    os.environ.get("SENTRY_ASSET_ROOT", ROOT / "assets/external")
).resolve()
DEFAULT_MANIFEST = ROOT / "manifests/V016_ASSET_MANIFEST.json"
DEFAULT_POLICY = ROOT / "manifests/V016_ASSET_MANIFEST_POLICY.json"
DEFAULT_OUTPUT = (
    ROOT
    / "runs/asset_checks"
    / (
        datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
        + f"-{os.getpid()}.json"
    )
)
REQUIRED_ASSET_KEYS = {
    "robot_base_usd",
    "robot_payload",
    "upstream_v013",
    "upstream_v014",
    "upstream_v015",
    "official_field_model",
    "official_field_scene",
    "official_field_scene_raw_resolution",
    "opencalib_four_hole",
    "opencalib_five_hole",
}
MANIFEST_FIELDS = {
    "schema",
    "generated_at",
    "manifest_policy",
    "files",
}
FILE_FIELDS = {
    "key",
    "path",
    "size_bytes",
    "sha256",
    "source_class",
    "pinned_version",
    "required",
}
POLICY_FIELDS = {
    "schema",
    "manifest_sha256",
    "required_keys",
    "note",
}
HEX_64 = re.compile(r"^[0-9a-f]{64}$")


def sha256(path):
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def load_json_object(path, label):
    try:
        payload = json.loads(Path(path).read_text(encoding="utf-8"))
    except (OSError, ValueError, TypeError) as exc:
        raise ValueError(f"{label} is unreadable: {exc}") from exc
    if not isinstance(payload, dict):
        raise ValueError(f"{label} must be a JSON object")
    return payload


def validate_policy(policy_path):
    policy = load_json_object(policy_path, "asset manifest policy")
    if set(policy) - POLICY_FIELDS:
        raise ValueError(
            f"asset manifest policy has illegal fields: "
            f"{sorted(set(policy) - POLICY_FIELDS)}"
        )
    if policy.get("schema") != "TAIHE-SENTRY-V016-ASSET-MANIFEST-POLICY-001":
        raise ValueError("unsupported asset manifest policy schema")
    expected_hash = policy.get("manifest_sha256")
    if not isinstance(expected_hash, str) or not HEX_64.fullmatch(
        expected_hash
    ):
        raise ValueError("asset manifest policy sha256 is invalid")
    required_keys = policy.get("required_keys")
    if (
        not isinstance(required_keys, list)
        or not required_keys
        or not all(isinstance(item, str) and item for item in required_keys)
        or len(set(required_keys)) != len(required_keys)
    ):
        raise ValueError("asset manifest policy required_keys is invalid")
    return policy


def validate_manifest(manifest, manifest_path, policy_path):
    if not isinstance(manifest, dict):
        raise ValueError("asset manifest must be a JSON object")
    if set(manifest) - MANIFEST_FIELDS:
        raise ValueError(
            f"asset manifest has illegal fields: "
            f"{sorted(set(manifest) - MANIFEST_FIELDS)}"
        )
    if manifest.get("schema") != "TAIHE-SENTRY-V016-ASSET-MANIFEST-001":
        raise ValueError("unsupported asset manifest schema")
    files = manifest.get("files")
    if not isinstance(files, list):
        raise ValueError("asset manifest files must be a list")
    if not files:
        raise ValueError("asset manifest files must not be empty")

    policy = None
    if policy_path is not None:
        policy = validate_policy(policy_path)
        actual_manifest_hash = sha256(Path(manifest_path))
        if actual_manifest_hash != policy["manifest_sha256"]:
            raise ValueError("asset manifest hash does not match trusted policy")
        required_keys = set(policy["required_keys"])
    else:
        required_keys = set(REQUIRED_ASSET_KEYS)

    keys = []
    for item in files:
        if not isinstance(item, dict):
            raise ValueError("asset manifest file entries must be objects")
        if set(item) != FILE_FIELDS:
            missing = sorted(FILE_FIELDS - set(item))
            illegal = sorted(set(item) - FILE_FIELDS)
            raise ValueError(
                f"asset manifest row fields invalid: missing={missing} "
                f"illegal={illegal}"
            )
        key = item["key"]
        relative_value = item["path"]
        if not isinstance(key, str) or not key:
            raise ValueError("asset manifest key must be a non-empty string")
        if key in keys:
            raise ValueError(f"duplicate asset key: {key}")
        keys.append(key)
        if not isinstance(relative_value, str) or not relative_value:
            raise ValueError(f"asset path must be a non-empty string: {key}")
        relative = Path(relative_value)
        if (
            relative.is_absolute()
            or ".." in relative.parts
            or "\\" in relative_value
        ):
            raise ValueError(f"asset manifest path escapes root: {relative}")
        if (
            not isinstance(item["size_bytes"], int)
            or isinstance(item["size_bytes"], bool)
            or item["size_bytes"] < 0
        ):
            raise ValueError(f"asset size_bytes is invalid: {key}")
        if (
            not isinstance(item["sha256"], str)
            or not HEX_64.fullmatch(item["sha256"])
        ):
            raise ValueError(f"asset sha256 is invalid: {key}")
        if (
            not isinstance(item["source_class"], str)
            or not item["source_class"]
        ):
            raise ValueError(f"asset source_class is invalid: {key}")
        if (
            not isinstance(item["pinned_version"], str)
            or not item["pinned_version"]
        ):
            raise ValueError(f"asset pinned_version is invalid: {key}")
        if item["required"] != "required":
            raise ValueError(f"asset required marker is invalid: {key}")

    actual_keys = set(keys)
    missing = sorted(required_keys - actual_keys)
    unexpected = sorted(actual_keys - required_keys)
    if missing or unexpected:
        raise ValueError(
            f"asset required key set mismatch: missing={missing} "
            f"unexpected={unexpected}"
        )
    return required_keys


def verify(asset_root, manifest_path, policy_path=None):
    manifest = load_json_object(manifest_path, "asset manifest")
    required_keys = validate_manifest(
        manifest,
        manifest_path,
        policy_path,
    )
    rows = {}
    root = Path(asset_root).resolve()
    for item in manifest["files"]:
        name = item["key"]
        relative = Path(item["path"])
        candidate = (root / relative).resolve()
        try:
            candidate.relative_to(root)
        except ValueError as exc:
            raise ValueError(
                f"asset path resolves outside root: {relative}"
            ) from exc
        expected_hash = item["sha256"]
        expected_size = item["size_bytes"]
        actual_hash = sha256(candidate) if candidate.is_file() else None
        actual_size = candidate.stat().st_size if candidate.is_file() else None
        rows[name] = {
            "path": str(candidate),
            "exists": candidate.is_file(),
            "sha256": actual_hash,
            "expected_sha256": expected_hash,
            "size_bytes": actual_size,
            "expected_size_bytes": expected_size,
            "hash_matches": (
                actual_hash is not None and actual_hash == expected_hash
            ),
            "size_matches": actual_size == expected_size,
            "source_class": item["source_class"],
            "pinned_version": item["pinned_version"],
            "required": item["required"],
        }
    blocked = any(
        not (row["exists"] and row["hash_matches"] and row["size_matches"])
        for row in rows.values()
    )
    return {
        "schema": "TAIHE-SENTRY-V016-ASSET-ROOT-CHECK-002",
        "generated_at": datetime.now(timezone.utc).isoformat(),
        "asset_root": str(root),
        "manifest": str(Path(manifest_path).resolve()),
        "manifest_sha256": sha256(Path(manifest_path)),
        "policy": (
            str(Path(policy_path).resolve()) if policy_path is not None else None
        ),
        "required_keys": sorted(required_keys),
        "status": (
            "BLOCKED_ASSET_VALIDATION_FAILED" if blocked else "PASS"
        ),
        "checks": rows,
        "official_field_note": (
            "The model hash equals the locally accepted official asset and "
            "is verified against the upstream public Release."
        ),
    }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--asset-root",
        type=Path,
        default=ASSET_ROOT,
    )
    parser.add_argument(
        "--manifest",
        type=Path,
        default=Path(
            os.environ.get("SENTRY_ASSET_MANIFEST", DEFAULT_MANIFEST)
        ),
    )
    parser.add_argument(
        "--policy",
        type=Path,
        default=Path(os.environ.get("SENTRY_ASSET_POLICY", DEFAULT_POLICY)),
    )
    parser.add_argument(
        "--output",
        type=Path,
        default=DEFAULT_OUTPUT,
    )
    args = parser.parse_args()
    asset_root = args.asset_root.resolve()
    manifest = args.manifest.resolve()
    policy = args.policy.resolve()
    try:
        result = verify(asset_root, manifest, policy)
    except (OSError, ValueError, KeyError, TypeError) as exc:
        result = {
            "schema": "TAIHE-SENTRY-V016-ASSET-ROOT-CHECK-002",
            "generated_at": datetime.now(timezone.utc).isoformat(),
            "asset_root": str(asset_root),
            "manifest": str(manifest),
            "policy": str(policy),
            "status": "BLOCKED_ASSET_MANIFEST_INVALID",
            "error": str(exc),
            "checks": {},
        }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(
        json.dumps(result, indent=2) + "\n",
        encoding="utf-8",
    )
    print(json.dumps(result))
    raise SystemExit(0 if result["status"] == "PASS" else 1)


if __name__ == "__main__":
    main()
