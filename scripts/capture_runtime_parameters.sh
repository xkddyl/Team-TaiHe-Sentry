#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
set +u
source /opt/ros/jazzy/setup.bash
source "$ROOT/ros2_ws/install/setup.bash"
set -u
export ROS_DOMAIN_ID=197
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp

tmpdir="$(mktemp -d)"
node_pid=""
cleanup() {
  if [[ -n "$node_pid" ]] && kill -0 "$node_pid" 2>/dev/null; then
    kill -INT "$node_pid" 2>/dev/null || true
    for _ in $(seq 1 20); do
      kill -0 "$node_pid" 2>/dev/null || break
      sleep 0.1
    done
  fi
  rm -rf -- "$tmpdir"
}
trap cleanup EXIT

ros2 run sentry_slam slam --ros-args \
  --params-file "$ROOT/ros2_ws/src/sentry_slam/config/slam.yaml" \
  -p profile_enabled:=false \
  -p map_directory:="$tmpdir/map" \
  -p formal_map_directory:="$tmpdir/formal" \
  >"$tmpdir/node.log" 2>&1 &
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
  mkdir -p manifests
  python3 - "$ROOT/manifests/ROS_PARAMETER_SNAPSHOT.json" "$tmpdir/node.log" <<'PY'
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

ros2 param dump /sentry_slam --no-daemon --spin-time 2 \
  >"$tmpdir/runtime.yaml"
mkdir -p manifests
python3 - "$tmpdir/runtime.yaml" manifests/ROS_PARAMETER_DUMP.yaml <<'PY'
import sys
from pathlib import Path
source, destination = map(Path, sys.argv[1:])
destination.write_text(
    source.read_text(encoding="utf-8").rstrip() + "\n",
    encoding="utf-8",
)
PY

installed_config="$ROOT/ros2_ws/install/sentry_slam/share/sentry_slam/config/slam.yaml"
python3 - "$ROOT" "$ROOT/ros2_ws/src/sentry_slam/config/slam.yaml" \
  "$installed_config" "$tmpdir/runtime.yaml" \
  "$ROOT/manifests/ROS_PARAMETER_SNAPSHOT.json" <<'PY'
import hashlib
import json
import sys
from datetime import datetime, timezone
from pathlib import Path

import yaml

root = Path(sys.argv[1])
configured_path, installed_path, runtime_path, output = map(
    Path, sys.argv[2:]
)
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
        else "FAIL"
    ),
    "configured_sha256": configured_sha,
    "installed_config_sha256": installed_sha,
    "runtime_dump": "manifests/ROS_PARAMETER_DUMP.yaml",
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
