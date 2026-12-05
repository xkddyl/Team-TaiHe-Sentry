import hashlib
import json
import subprocess
import sys

import numpy as np
import pytest

from sentry_slam.slam_node import (
    exchange_directories,
    formal_map_write_allowed,
    load_contiguous_keyframe_scans,
    promote_staged_directory,
    verify_map_manifest,
)


def sha256(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def test_map_manifest_detects_missing_and_modified_files(tmp_path):
    (tmp_path / "global_map.pcd").write_text("map\n", encoding="utf-8")
    manifest = {
        "schema": "TAIHE-SENTRY-MAP-MANIFEST-001",
        "files": [
            {
                "path": "global_map.pcd",
                "size_bytes": 4,
                "sha256": sha256(tmp_path / "global_map.pcd"),
            },
            {
                "path": "map.pgm",
                "size_bytes": 1,
                "sha256": "0" * 64,
            },
        ],
    }
    (tmp_path / "map_manifest.json").write_text(
        json.dumps(manifest), encoding="utf-8"
    )
    result = verify_map_manifest(tmp_path)
    assert result["status"] == "FAIL"
    assert result["missing"] == ["map.pgm"]

    (tmp_path / "map.pgm").write_bytes(b"x")
    (tmp_path / "global_map.pcd").write_text("bad\n", encoding="utf-8")
    result = verify_map_manifest(tmp_path)
    assert result["status"] == "FAIL"
    assert "global_map.pcd" in result["hash_mismatches"]
    assert result["unexpected"] == []


def test_map_manifest_rejects_unlisted_file(tmp_path):
    tracked = tmp_path / "tracked.txt"
    tracked.write_text("tracked\n", encoding="utf-8")
    manifest = {
        "schema": "TAIHE-SENTRY-MAP-MANIFEST-002",
        "complete_file_set": True,
        "files": [
            {
                "path": "tracked.txt",
                "size_bytes": tracked.stat().st_size,
                "sha256": sha256(tracked),
            }
        ],
    }
    (tmp_path / "map_manifest.json").write_text(
        json.dumps(manifest), encoding="utf-8"
    )
    assert verify_map_manifest(tmp_path)["status"] == "PASS"
    (tmp_path / "unexpected.tmp").write_text("x", encoding="utf-8")
    result = verify_map_manifest(tmp_path)
    assert result["status"] == "FAIL"
    assert result["unexpected"] == ["unexpected.tmp"]


def test_staged_directory_promotion_replaces_complete_file_set(tmp_path):
    target = tmp_path / "map"
    target.mkdir()
    (target / "old.txt").write_text("old\n", encoding="utf-8")
    staging = tmp_path / ".map.staging"
    staging.mkdir()
    (staging / "new.txt").write_text("new\n", encoding="utf-8")
    promote_staged_directory(staging, target)
    assert (target / "new.txt").read_text(encoding="utf-8") == "new\n"
    assert not (target / "old.txt").exists()
    assert not staging.exists()


def test_staged_directory_promotion_rolls_back_on_commit_failure(
    tmp_path, monkeypatch
):
    target = tmp_path / "map"
    target.mkdir()
    (target / "old.txt").write_text("old\n", encoding="utf-8")
    staging = tmp_path / ".map.staging"
    staging.mkdir()
    (staging / "new.txt").write_text("new\n", encoding="utf-8")
    monkeypatch.setattr(
        "sentry_slam.slam_node.exchange_directories",
        lambda *_args: (_ for _ in ()).throw(
            OSError("injected directory commit failure")
        ),
    )
    try:
        promote_staged_directory(staging, target)
    except OSError as exc:
        assert "injected" in str(exc)
    else:
        raise AssertionError("promotion failure must propagate")
    assert (target / "old.txt").read_text(encoding="utf-8") == "old\n"
    assert not (target / "new.txt").exists()


def test_directory_exchange_is_atomically_observable(tmp_path):
    target = tmp_path / "map"
    target.mkdir()
    (target / "generation.txt").write_text("old\n", encoding="utf-8")
    staging = tmp_path / ".map.staging"
    staging.mkdir()
    (staging / "generation.txt").write_text("new\n", encoding="utf-8")
    exchange_directories(staging, target)
    assert (target / "generation.txt").read_text(encoding="utf-8") == "new\n"
    assert (staging / "generation.txt").read_text(encoding="utf-8") == "old\n"
    assert not (target / "temporary").exists()


def test_abrupt_exit_after_exchange_leaves_complete_new_map(tmp_path):
    target = tmp_path / "map"
    target.mkdir()
    (target / "generation.txt").write_text("old\n", encoding="utf-8")
    staging = tmp_path / ".map.staging"
    staging.mkdir()
    (staging / "generation.txt").write_text("new\n", encoding="utf-8")
    script = (
        "import os,sys;"
        "from sentry_slam.slam_node import exchange_directories;"
        "exchange_directories(sys.argv[1],sys.argv[2]);"
        "os._exit(0)"
    )
    completed = subprocess.run(
        [sys.executable, "-c", script, str(staging), str(target)],
        check=False,
        text=True,
        capture_output=True,
    )
    assert completed.returncode == 0, completed.stderr
    assert (target / "generation.txt").read_text(encoding="utf-8") == "new\n"
    assert (staging / "generation.txt").read_text(encoding="utf-8") == "old\n"


def test_invalid_manifest_and_unsafe_paths_are_rejected(tmp_path):
    (tmp_path / "map_manifest.json").write_text("{", encoding="utf-8")
    assert verify_map_manifest(tmp_path)["status"] == "INVALID_MANIFEST"
    manifest = {
        "schema": "TAIHE-SENTRY-MAP-MANIFEST-002",
        "complete_file_set": True,
        "files": [
            {
                "path": "../escape",
                "size_bytes": 0,
                "sha256": "0" * 64,
            }
        ],
    }
    (tmp_path / "map_manifest.json").write_text(
        json.dumps(manifest), encoding="utf-8"
    )
    result = verify_map_manifest(tmp_path)
    assert result["status"] == "INVALID_MANIFEST"
    assert "escapes" in result["error"]


def test_map_manifest_rejects_empty_and_duplicate_paths(tmp_path):
    manifest = {
        "schema": "TAIHE-SENTRY-MAP-MANIFEST-002",
        "complete_file_set": True,
        "files": [],
    }
    (tmp_path / "map_manifest.json").write_text(
        json.dumps(manifest), encoding="utf-8"
    )
    assert verify_map_manifest(tmp_path)["status"] == "INVALID_MANIFEST"

    tracked = tmp_path / "tracked.txt"
    tracked.write_text("tracked\n", encoding="utf-8")
    row = {
        "path": "tracked.txt",
        "size_bytes": tracked.stat().st_size,
        "sha256": sha256(tracked),
    }
    manifest["files"] = [row, dict(row)]
    (tmp_path / "map_manifest.json").write_text(
        json.dumps(manifest), encoding="utf-8"
    )
    result = verify_map_manifest(tmp_path)
    assert result["status"] == "INVALID_MANIFEST"
    assert "duplicate" in result["error"]


def test_formal_map_writes_require_explicit_override():
    assert not formal_map_write_allowed(
        "/project/maps/formal", "/project/maps/formal", False
    )
    assert formal_map_write_allowed(
        "/project/maps/formal", "/project/maps/formal", True
    )
    assert formal_map_write_allowed(
        "/project/maps/candidate", "/project/maps/formal", False
    )


def test_safe_keyframe_scan_loader_rejects_bad_offsets(tmp_path):
    good = tmp_path / "good.npz"
    np.savez(
        good,
        points=np.asarray([[0, 0, 0], [1, 0, 0]], dtype=np.float32),
        offsets=np.asarray([0, 1, 2], dtype=np.int64),
    )
    scans = load_contiguous_keyframe_scans(good)
    assert [len(scan) for scan in scans] == [1, 1]
    bad = tmp_path / "bad.npz"
    np.savez(
        bad,
        points=np.asarray([[0, 0, 0]], dtype=np.float32),
        offsets=np.asarray([0, 2], dtype=np.int64),
    )
    with pytest.raises(ValueError, match="do not cover"):
        load_contiguous_keyframe_scans(bad)


@pytest.mark.parametrize("schema", [[], {}, ["TAIHE-SENTRY-MAP-MANIFEST-002"]])
def test_map_manifest_rejects_non_string_schema_without_exception(tmp_path, schema):
    (tmp_path / "map_manifest.json").write_text(json.dumps({
        "schema": schema, "files": [{"path": "map.pcd"}],
    }))
    assert verify_map_manifest(tmp_path)["status"] == "INVALID_MANIFEST"


def test_map_manifest_detects_unlisted_nested_manifest(tmp_path):
    tracked = tmp_path / "global_map.pcd"
    tracked.write_bytes(b"map")
    (tmp_path / "map_manifest.json").write_text(json.dumps({
        "schema": "TAIHE-SENTRY-MAP-MANIFEST-002", "complete_file_set": True,
        "files": [{"path": tracked.name, "size_bytes": 3, "sha256": sha256(tracked)}],
    }))
    (tmp_path / "old_generation").mkdir()
    (tmp_path / "old_generation" / "map_manifest.json").write_text("stale")
    result = verify_map_manifest(tmp_path)
    assert result["status"] == "FAIL"
    assert result["unexpected"] == ["old_generation/map_manifest.json"]
