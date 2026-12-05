"""Create immutable, traceable experiment session directories."""

from __future__ import annotations

import hashlib
import json
import os
import subprocess
import uuid
from datetime import datetime, timezone
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]


def sha256_file(path):
    digest = hashlib.sha256()
    with Path(path).open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def artifact_manifest(paths):
    rows = []
    for raw in paths:
        path = Path(raw)
        if not path.is_absolute():
            path = ROOT / path
        candidates = [path] if path.is_file() else sorted(
            item for item in path.rglob("*") if item.is_file()
        )
        if not candidates:
            raise ValueError(f"required artifact is missing or empty: {path}")
        for item in candidates:
            try:
                relative = str(item.resolve().relative_to(ROOT))
            except ValueError:
                relative = str(item.resolve())
            rows.append(
                {
                    "path": relative,
                    "size_bytes": item.stat().st_size,
                    "sha256": sha256_file(item),
                }
            )
    if not rows:
        raise ValueError("at least one source artifact is required")
    return rows


def git_state():
    commit = subprocess.run(
        ["git", "rev-parse", "HEAD"],
        cwd=ROOT,
        check=False,
        text=True,
        capture_output=True,
    )
    status = subprocess.run(
        ["git", "status", "--porcelain=v1"],
        cwd=ROOT,
        check=False,
        text=True,
        capture_output=True,
    )
    return {
        "commit": commit.stdout.strip() or "UNKNOWN",
        "dirty": bool(status.stdout.strip()),
        "dirty_entries": status.stdout.splitlines(),
    }


def begin_run(base_directory, experiment, artifact_paths, parameters):
    artifacts = artifact_manifest(artifact_paths)
    base_directory = Path(base_directory)
    now = datetime.now(timezone.utc)
    run_id = now.strftime("%Y%m%dT%H%M%SZ") + "-" + uuid.uuid4().hex[:8]
    run_directory = base_directory / "sessions" / run_id
    run_directory.mkdir(parents=True, exist_ok=False)
    (run_directory / "PARAMETER_SNAPSHOT.json").write_text(
        json.dumps(parameters, indent=2, sort_keys=True) + "\n",
        encoding="utf-8",
    )
    manifest = {
        "schema": "TAIHE-SENTRY-RUN-MANIFEST-001",
        "run_id": run_id,
        "experiment": experiment,
        "started_at_utc": now.isoformat(),
        "git": git_state(),
        "artifact_manifest": artifacts,
    }
    write_json_atomic(run_directory / "RUN_MANIFEST.json", manifest)
    return run_directory


def write_json_atomic(path, payload):
    path = Path(path)
    temporary = path.with_name(path.name + f".tmp-{os.getpid()}")
    temporary.write_text(
        json.dumps(payload, indent=2, allow_nan=False) + "\n",
        encoding="utf-8",
    )
    os.replace(temporary, path)


def finish_run(run_directory, result, status, failure_reason=None):
    run_directory = Path(run_directory)
    if (run_directory / "RESULT.json").exists():
        raise FileExistsError("run RESULT.json already exists")
    manifest_path = run_directory / "RUN_MANIFEST.json"
    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    manifest.update(
        {
            "finished_at_utc": datetime.now(timezone.utc).isoformat(),
            "status": status,
            "failure_reason": failure_reason,
            "result_sha256": None,
        }
    )
    result_path = run_directory / "RESULT.json"
    write_json_atomic(result_path, result)
    manifest["result_sha256"] = sha256_file(result_path)
    write_json_atomic(manifest_path, manifest)
    latest = run_directory.parents[1] / "latest.json"
    write_json_atomic(
        latest,
        {
            "run_id": manifest["run_id"],
            "status": status,
            "run_directory": str(run_directory.relative_to(run_directory.parents[1])),
            "manifest_sha256": sha256_file(manifest_path),
            "result_sha256": manifest["result_sha256"],
        },
    )
    return result_path
