import hashlib
import json
import os
import subprocess
import sys
from pathlib import Path

import pytest

from scripts.check_asset_root import verify


ROOT = Path(__file__).resolve().parents[1]


def make_manifest(tmp_path, payload=b"asset\n"):
    root = tmp_path / "assets"
    root.mkdir()
    path = root / "required.bin"
    path.write_bytes(payload)
    manifest = {
        "schema": "TAIHE-SENTRY-V016-ASSET-MANIFEST-001",
        "manifest_policy": "Any mismatch blocks recovery.",
        "files": [
            {
                "key": "required_asset",
                "path": "required.bin",
                "size_bytes": len(payload),
                "sha256": hashlib.sha256(payload).hexdigest(),
                "source_class": "test",
                "pinned_version": "v1",
                "required": "required",
            }
        ],
    }
    manifest_path = tmp_path / "manifest.json"
    manifest_path.write_text(json.dumps(manifest), encoding="utf-8")
    policy = {
        "schema": "TAIHE-SENTRY-V016-ASSET-MANIFEST-POLICY-001",
        "manifest_sha256": hashlib.sha256(
            manifest_path.read_bytes()
        ).hexdigest(),
        "required_keys": ["required_asset"],
        "note": "Test policy.",
    }
    policy_path = tmp_path / "asset-policy.json"
    policy_path.write_text(json.dumps(policy), encoding="utf-8")
    return root, manifest_path, policy_path, path


def test_asset_manifest_missing_and_corruption_block_restore(tmp_path):
    root, manifest, policy, asset = make_manifest(tmp_path)
    assert verify(root, manifest, policy)["status"] == "PASS"
    asset.write_bytes(b"tampered\n")
    corrupted = verify(root, manifest, policy)
    assert corrupted["status"] == "BLOCKED_ASSET_VALIDATION_FAILED"
    assert not corrupted["checks"]["required_asset"]["hash_matches"]
    asset.unlink()
    missing = verify(root, manifest, policy)
    assert missing["status"] == "BLOCKED_ASSET_VALIDATION_FAILED"
    assert not missing["checks"]["required_asset"]["exists"]


def test_asset_manifest_cli_returns_nonzero_on_failure(tmp_path):
    root, manifest, policy, asset = make_manifest(tmp_path)
    asset.write_bytes(b"tampered\n")
    output = tmp_path / "asset_check.json"
    completed = subprocess.run(
        [
            sys.executable,
            str(ROOT / "scripts/check_asset_root.py"),
            "--asset-root",
            str(root),
            "--manifest",
            str(manifest),
            "--policy",
            str(policy),
            "--output",
            str(output),
        ],
        cwd=ROOT,
        env=os.environ.copy(),
        check=False,
        text=True,
        capture_output=True,
    )
    assert completed.returncode != 0
    assert json.loads(output.read_text())["status"] == (
        "BLOCKED_ASSET_VALIDATION_FAILED"
    )


def test_asset_manifest_rejects_empty_duplicate_and_malformed_rows(tmp_path):
    root = tmp_path / "assets"
    root.mkdir()
    manifest_path = tmp_path / "manifest.json"
    manifest_path.write_text(
        json.dumps(
            {
                "schema": "TAIHE-SENTRY-V016-ASSET-MANIFEST-001",
                "files": [],
            }
        ),
        encoding="utf-8",
    )
    with pytest.raises(ValueError, match="must not be empty"):
        verify(root, manifest_path)

    row = {
        "key": "required_asset",
        "path": "required.bin",
        "size_bytes": 1,
        "sha256": "0" * 64,
        "source_class": "test",
        "pinned_version": "v1",
        "required": "required",
    }
    manifest_path.write_text(
        json.dumps(
            {
                "schema": "TAIHE-SENTRY-V016-ASSET-MANIFEST-001",
                "files": [row, dict(row)],
            }
        ),
        encoding="utf-8",
    )
    with pytest.raises(ValueError, match="duplicate asset key"):
        verify(root, manifest_path)

    invalid_size = dict(row, size_bytes=True)
    manifest_path.write_text(
        json.dumps(
            {
                "schema": "TAIHE-SENTRY-V016-ASSET-MANIFEST-001",
                "files": [invalid_size],
            }
        ),
        encoding="utf-8",
    )
    with pytest.raises(ValueError, match="size_bytes"):
        verify(root, manifest_path)

    invalid_hash = dict(row, sha256="ABC")
    manifest_path.write_text(
        json.dumps(
            {
                "schema": "TAIHE-SENTRY-V016-ASSET-MANIFEST-001",
                "files": [invalid_hash],
            }
        ),
        encoding="utf-8",
    )
    with pytest.raises(ValueError, match="sha256"):
        verify(root, manifest_path)

    traversal = dict(row, path="../outside.bin")
    manifest_path.write_text(
        json.dumps(
            {
                "schema": "TAIHE-SENTRY-V016-ASSET-MANIFEST-001",
                "files": [traversal],
            }
        ),
        encoding="utf-8",
    )
    with pytest.raises(ValueError, match="escapes root"):
        verify(root, manifest_path)

    illegal_field = dict(row, unchecked_override=True)
    manifest_path.write_text(
        json.dumps(
            {
                "schema": "TAIHE-SENTRY-V016-ASSET-MANIFEST-001",
                "files": [illegal_field],
            }
        ),
        encoding="utf-8",
    )
    with pytest.raises(ValueError, match="illegal"):
        verify(root, manifest_path)


def test_asset_manifest_requires_trusted_digest_and_exact_key_set(tmp_path):
    root, manifest, policy, _ = make_manifest(tmp_path)
    policy_payload = json.loads(policy.read_text(encoding="utf-8"))
    policy_payload["manifest_sha256"] = "0" * 64
    policy.write_text(json.dumps(policy_payload), encoding="utf-8")
    with pytest.raises(ValueError, match="trusted policy"):
        verify(root, manifest, policy)

    second = tmp_path / "second"
    second.mkdir()
    root, manifest, policy, _ = make_manifest(second)
    manifest_payload = json.loads(manifest.read_text(encoding="utf-8"))
    manifest_payload["files"][0]["key"] = "unexpected_asset"
    manifest.write_text(json.dumps(manifest_payload), encoding="utf-8")
    policy_payload = json.loads(policy.read_text(encoding="utf-8"))
    policy_payload["manifest_sha256"] = hashlib.sha256(
        manifest.read_bytes()
    ).hexdigest()
    policy.write_text(json.dumps(policy_payload), encoding="utf-8")
    with pytest.raises(ValueError, match="required key set mismatch"):
        verify(root, manifest, policy)
