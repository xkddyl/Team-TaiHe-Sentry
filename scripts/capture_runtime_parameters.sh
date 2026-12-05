#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
RUN_DIR="${SENTRY_PARAMETER_RUN_DIR:-$ROOT/runs/parameter_snapshots/$(date -u +%Y%m%dT%H%M%SZ)}"
SNAPSHOT_PATH="$RUN_DIR/ROS_PARAMETER_SNAPSHOT.json"
DUMP_PATH="$RUN_DIR/ROS_PARAMETER_DUMP.yaml"
if [[ -e "$RUN_DIR" ]]; then
  echo "Refusing to overwrite parameter evidence: $RUN_DIR" >&2
  exit 3
fi
mkdir -p "$(dirname "$RUN_DIR")"
mkdir "$RUN_DIR"
phase="ENVIRONMENT_SETUP"
node_pid=""
tmpdir=""
cleanup() {
  if [[ -n "$node_pid" ]] && kill -0 "$node_pid" 2>/dev/null; then
    kill -INT "$node_pid" 2>/dev/null || true
    for _ in $(seq 1 20); do
      kill -0 "$node_pid" 2>/dev/null || break
      sleep 0.1
    done
  fi
  if [[ -n "$tmpdir" ]]; then
    rm -rf -- "$tmpdir"
  fi
}
finish_capture() {
  local exit_code=$?
  trap - EXIT
  local receipt_code=0
  local cleanup_code=0
  python3 - "$SNAPSHOT_PATH" "$exit_code" "$phase" "$RUN_DIR" <<'RECEIPT' || receipt_code=$?
import json
import sys
from pathlib import Path
from datetime import datetime, timezone
path, code, phase, run_dir = sys.argv[1:]
path = Path(path)
invalid = False
try:
    payload = json.loads(path.read_text()) if path.is_file() else None
    if payload is not None and not isinstance(payload, dict):
        raise ValueError("capture receipt must be a JSON object")
except (ValueError, UnicodeError) as exc:
    invalid = True
    backup = path.with_suffix(path.suffix + ".invalid")
    if backup.exists():
        raise FileExistsError(f"refusing to overwrite corrupt receipt: {backup}")
    path.rename(backup)
    payload = {"status": "FAIL", "reason": "INVALID_CAPTURE_RECEIPT",
               "error": str(exc), "invalid_receipt": str(backup)}
if payload is None:
    payload = {
        "schema": "TAIHE-SENTRY-ROS-PARAMETER-SNAPSHOT-001",
        "generated_at": datetime.now(timezone.utc).isoformat(),
        "status": "FAIL",
        "reason": "CAPTURE_FAILED",
    }
if invalid and int(code) == 0:
    code = "1"
payload.update(capture_exit_code=int(code), capture_phase=phase,
               diagnostic_directory=run_dir)
if int(code) != 0:
    payload["status"] = "FAIL"
path.write_text(json.dumps(payload, indent=2) + "\n")
raise SystemExit(1 if payload["status"] == "FAIL" else 0)
RECEIPT
  # Receipt generation itself can fail (disk/full, unreadable JSON, Python error).
  # It must never prevent reaping the node owned by this capture.
  cleanup || cleanup_code=$?
  if [[ "$exit_code" == "0" ]]; then
    exit_code="$receipt_code"
    [[ "$exit_code" != "0" ]] || exit_code="$cleanup_code"
  fi
  exit "$exit_code"
}
trap finish_capture EXIT
set +u
source /opt/ros/jazzy/setup.bash
source "$ROOT/ros2_ws/install/setup.bash"
set -u
export ROS_DOMAIN_ID=197
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp

tmpdir="$(mktemp -d)"
phase="NODE_DISCOVERY"

ros2 run sentry_slam slam --ros-args \
  --params-file "$ROOT/ros2_ws/src/sentry_slam/config/slam.yaml" \
  -p profile_enabled:=false \
  -p map_directory:="$tmpdir/map" \
  -p formal_map_directory:="$tmpdir/formal" \
  >"$RUN_DIR/node.stdout" 2>"$RUN_DIR/node.stderr" &
node_pid=$!

node_seen=0
for _ in $(seq 1 80); do
  if ros2 node list --no-daemon --spin-time 1 2>/dev/null \
    | grep -qx '/sentry_slam'; then
    node_seen=1
    break
  fi
  if ! kill -0 "$node_pid" 2>/dev/null; then
    break
  fi
  sleep 0.25
done

if [[ "$node_seen" != "1" ]]; then
  python3 - "$SNAPSHOT_PATH" "$RUN_DIR/node.stderr" <<'PY'
import json
import sys
from datetime import datetime, timezone
path, log_path = sys.argv[1:]
payload = {
    "schema": "TAIHE-SENTRY-ROS-PARAMETER-SNAPSHOT-001",
    "generated_at": datetime.now(timezone.utc).isoformat(),
    "status": "FAIL",
    "reason": "NODE_NOT_OBSERVED",
    "node_log_tail": open(log_path, encoding="utf-8", errors="replace").read()[-4000:],
}
open(path, "w", encoding="utf-8").write(json.dumps(payload, indent=2) + "\n")
PY
  exit 1
fi

phase="PARAMETER_DUMP"
# Jazzy's dump verb prints YAML with Python print() and has no --output-dir.
# Route that Python stream directly to the artifact; keep native DDS fd output
# in diagnostics without filtering or repairing either stream.
python3 - "$DUMP_PATH" >"$RUN_DIR/dump.stdout" 2>"$RUN_DIR/dump.stderr" <<'DUMP'
import contextlib
import sys
from pathlib import Path
from ros2cli.cli import main
with Path(sys.argv[1]).open("w", encoding="utf-8") as stream:
    with contextlib.redirect_stdout(stream):
        code = main(argv=["param", "dump", "/sentry_slam", "--no-daemon", "--spin-time", "2"])
raise SystemExit(code)
DUMP
phase="PARAMETER_VALIDATION"

installed_config="$ROOT/ros2_ws/install/sentry_slam/share/sentry_slam/config/slam.yaml"
python3 - "$ROOT" "$ROOT/ros2_ws/src/sentry_slam/config/slam.yaml" \
  "$installed_config" "$DUMP_PATH" \
  "$SNAPSHOT_PATH" "$DUMP_PATH" "$RUN_DIR" "$tmpdir" <<'PY'
import hashlib
import json
import sys
from datetime import datetime, timezone
from pathlib import Path

import yaml

root = Path(sys.argv[1])
configured_path = Path(sys.argv[2])
installed_path = Path(sys.argv[3])
runtime_path = Path(sys.argv[4])
output = Path(sys.argv[5])
dump_path = Path(sys.argv[6])
run_dir = Path(sys.argv[7])
capture_root = Path(sys.argv[8]).resolve()
sys.path.insert(0, str(root / "scripts"))
from audit_slam_parameters import source_defaults

def sha256(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()

configured = yaml.safe_load(configured_path.read_text(encoding="utf-8"))
configured = configured["sentry_slam"]["ros__parameters"]
runtime = yaml.safe_load(runtime_path.read_text(encoding="utf-8"))
runtime = runtime.get("/sentry_slam", {}).get("ros__parameters", runtime.get("ros__parameters", {}))
defaults = source_defaults()
overrides = {
    "profile_enabled": False,
    "map_directory": "CAPTURE_OVERRIDE",
    "formal_map_directory": "CAPTURE_OVERRIDE",
}
rows = []
for name in sorted(set(defaults) | set(configured)):
    actual = runtime.get(name, "MISSING")
    source_default = defaults.get(name, "MISSING")
    configured_value = configured.get(name, "MISSING")
    expected = overrides.get(
        name,
        configured_value if configured_value != "MISSING" else source_default,
    )
    consistent = (
        actual != "MISSING"
        if expected == "CAPTURE_OVERRIDE"
        else actual == expected
    )
    rows.append({
        "parameter": name,
        "source_default": source_default,
        "config_value": configured_value,
        "expected_runtime": expected,
        "runtime_value": actual,
        "origin": (
            "CAPTURE_OVERRIDE"
            if name in overrides
            else "YAML"
            if name in configured
            else "SOURCE_DEFAULT"
        ),
        "consistent": consistent,
    })
allowed_runtime_only = {
    "start_type_description_service",
    "qos_overrides",
}
missing_from_runtime = [
    row["parameter"]
    for row in rows
    if row["runtime_value"] == "MISSING"
]
unexpected_runtime = sorted(
    set(runtime) - set(defaults) - set(configured) - allowed_runtime_only
)
inconsistent = [
    row["parameter"] for row in rows if not row["consistent"]
]
map_directory = Path(str(runtime.get("map_directory", ""))).resolve()
formal_map_directory = Path(
    str(runtime.get("formal_map_directory", ""))
).resolve()
path_isolation_errors = []
if map_directory == formal_map_directory:
    path_isolation_errors.append("map and formal map directories are equal")
if map_directory.parent != capture_root:
    path_isolation_errors.append("map directory is outside capture temp root")
if formal_map_directory.parent != capture_root:
    path_isolation_errors.append(
        "formal map directory is outside capture temp root"
    )
installed_sha = sha256(installed_path) if installed_path.is_file() else "MISSING"
configured_sha = sha256(configured_path)
payload = {
    "schema": "TAIHE-SENTRY-ROS-PARAMETER-SNAPSHOT-001",
    "generated_at": datetime.now(timezone.utc).isoformat(),
    "status": (
        "PASS"
        if not inconsistent
        and not missing_from_runtime
        and not unexpected_runtime
        and installed_sha == configured_sha
        and not path_isolation_errors
        else "FAIL"
    ),
    "configured_sha256": configured_sha,
    "installed_config_sha256": installed_sha,
    "runtime_dump": str(dump_path),
    "parameter_run_dir": str(run_dir),
    "capture_temporary_root": str(capture_root),
    "map_directory": str(map_directory),
    "formal_map_directory": str(formal_map_directory),
    "path_isolation": (
        "PASS" if not path_isolation_errors else "FAIL"
    ),
    "path_isolation_errors": path_isolation_errors,
    "source_default_count": len(defaults),
    "configured_count": len(configured),
    "runtime_parameter_count": len(runtime),
    "allowed_runtime_only": sorted(allowed_runtime_only),
    "missing_from_runtime": missing_from_runtime,
    "unexpected_runtime": unexpected_runtime,
    "inconsistent_parameters": inconsistent,
    "rows": rows,
}
output.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")
raise SystemExit(0 if payload["status"] == "PASS" else 1)
PY
