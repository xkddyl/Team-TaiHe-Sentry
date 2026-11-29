import hashlib
import json
import os
import subprocess
import sys
from pathlib import Path

from scripts.check_asset_root import verify


ROOT = Path(__file__).resolve().parents[1]


def make_manifest(tmp_path, payload=b"asset\n"):
    root = tmp_path / "assets"
    root.mkdir()
    path = root / "required.bin"
    path.write_bytes(payload)
    manifest = {
        "schema": "TAIHE-SENTRY-V016-ASSET-MANIFEST-001",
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
    return root, manifest_path, path


def test_asset_manifest_missing_and_corruption_block_restore(tmp_path):
    root, manifest, asset = make_manifest(tmp_path)
    assert verify(root, manifest)["status"] == "PASS"
    asset.write_bytes(b"tampered\n")
    corrupted = verify(root, manifest)
    assert corrupted["status"] == "BLOCKED_ASSET_VALIDATION_FAILED"
    assert not corrupted["checks"]["required_asset"]["hash_matches"]
    asset.unlink()
    missing = verify(root, manifest)
    assert missing["status"] == "BLOCKED_ASSET_VALIDATION_FAILED"
    assert not missing["checks"]["required_asset"]["exists"]


def test_asset_manifest_cli_returns_nonzero_on_failure(tmp_path):
    root, manifest, asset = make_manifest(tmp_path)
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
