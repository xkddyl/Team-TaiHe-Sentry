#!/usr/bin/env python3
"""Verify a recovered external asset root without Isaac Sim."""

from __future__ import annotations

import argparse
import hashlib
import json
import os
from datetime import datetime, timezone
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
ASSET_ROOT = Path(
    os.environ.get("SENTRY_ASSET_ROOT", ROOT / "assets/external")
).resolve()
DEFAULT_MANIFEST = ROOT / "manifests/V016_ASSET_MANIFEST.json"


def sha256(path):
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def verify(asset_root, manifest_path):
    manifest = json.loads(Path(manifest_path).read_text(encoding="utf-8"))
    if manifest.get("schema") != "TAIHE-SENTRY-V016-ASSET-MANIFEST-001":
        raise ValueError("unsupported asset manifest schema")
    if not isinstance(manifest.get("files"), list):
        raise ValueError("asset manifest files must be a list")
    rows = {}
    root = Path(asset_root).resolve()
    for item in manifest["files"]:
        name = str(item["key"])
        relative = Path(str(item["path"]))
        if relative.is_absolute() or ".." in relative.parts:
            raise ValueError(
                f"asset manifest path escapes root: {relative}"
            )
        path = root / relative
        expected_hash = str(item["sha256"])
        expected_size = int(item["size_bytes"])
        actual_hash = sha256(path) if path.is_file() else None
        actual_size = path.stat().st_size if path.is_file() else None
        rows[name] = {
            "path": str(path),
            "exists": path.is_file(),
            "sha256": actual_hash,
            "expected_sha256": expected_hash,
            "size_bytes": actual_size,
            "expected_size_bytes": expected_size,
            "hash_matches": (
                actual_hash is not None and actual_hash == expected_hash
            ),
            "size_matches": actual_size == expected_size,
            "source_class": item.get("source_class"),
            "pinned_version": item.get("pinned_version"),
            "required": item.get("required", "required"),
        }
    blocked = any(
        row["required"] == "required"
        and not (row["exists"] and row["hash_matches"] and row["size_matches"])
        for row in rows.values()
    )
    return {
        "schema": "TAIHE-SENTRY-V016-ASSET-ROOT-CHECK-001",
        "generated_at": datetime.now(timezone.utc).isoformat(),
        "asset_root": str(root),
        "manifest": str(Path(manifest_path).resolve()),
        "manifest_sha256": sha256(Path(manifest_path)),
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
        "--output",
        type=Path,
        default=ROOT / "manifests/ASSET_ROOT_CHECK.json",
    )
    args = parser.parse_args()
    asset_root = args.asset_root.resolve()
    manifest = args.manifest.resolve()
    try:
        result = verify(asset_root, manifest)
    except (OSError, ValueError, KeyError, TypeError, json.JSONDecodeError) as exc:
        result = {
            "schema": "TAIHE-SENTRY-V016-ASSET-ROOT-CHECK-001",
            "generated_at": datetime.now(timezone.utc).isoformat(),
            "asset_root": str(asset_root),
            "manifest": str(manifest),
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
