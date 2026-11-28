#!/usr/bin/env bash

V0152_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
if [[ -f "$V0152_ROOT/.env" ]]; then
  set -a
  # shellcheck disable=SC1091
  source "$V0152_ROOT/.env"
  set +a
fi
V0152_ROS_SETUP="/opt/ros/jazzy/setup.bash"
V0152_WS_SETUP="$V0152_ROOT/ros2_ws/install/setup.bash"
V0152_RUNTIME="$V0152_ROOT/runtime"
V0152_RUNS="$V0152_ROOT/runs"
export V0152_ROOT V0152_ROS_SETUP V0152_WS_SETUP V0152_RUNTIME V0152_RUNS

v0152_source_ros() {
  set +u
  # shellcheck disable=SC1090
  source "$V0152_ROS_SETUP"
  export ROS_DISTRO=jazzy
  export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"
  export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-57}"
  if [[ -f "$V0152_WS_SETUP" ]]; then
    # shellcheck disable=SC1090
    source "$V0152_WS_SETUP"
  fi
  set -u
}

v0152_prepare() {
  mkdir -p "$V0152_RUNTIME" "$V0152_RUNS"
}

v0152_port_open() {
  python3 - <<'PY'
import socket
s = socket.socket()
s.settimeout(0.5)
try:
    raise SystemExit(0 if s.connect_ex(("127.0.0.1", 8226)) == 0 else 1)
finally:
    s.close()
PY
}

v0152_pid_alive() {
  local file="$1"
  [[ -f "$file" ]] || return 1
  local pid
  pid="$(tr -dc '0-9' < "$file")"
  [[ -n "$pid" ]] && kill -0 "$pid" 2>/dev/null
}

v0152_pid_owned_by_project() {
  local pid="$1"
  [[ -r "/proc/$pid/cwd" ]] || return 1
  local cwd
  cwd="$(readlink "/proc/$pid/cwd" 2>/dev/null || true)"
  cwd="${cwd% (deleted)}"
  [[ "$cwd" == "$V0152_ROOT" ]]
}

v0152_write_mode() {
  local mode="$1"
  local backend="$2"
  python3 - "$V0152_RUNTIME/mode.json" "$mode" "$backend" <<'PY'
import json
import sys
from datetime import datetime, timezone
path, mode, backend = sys.argv[1:]
payload = {
    "schema": "S-ROS-FUSION-01-V015-3-RUNTIME-MODE-001",
    "mode": mode,
    "backend": backend,
    "camera_render": mode in {"fusion", "acceptance", "recording", "gui_inspection"},
    "fusion": mode in {"fusion", "acceptance", "recording", "gui_inspection"},
    "rviz": mode == "gui_inspection",
    "recording": mode == "recording",
    "updated_at": datetime.now(timezone.utc).isoformat(),
}
open(path, "w", encoding="utf-8").write(json.dumps(payload, indent=2) + "\n")
PY
}

v0152_ros_node_exists() {
  local node="$1"
  ros2 node list --no-daemon --spin-time 3 2>/dev/null | grep -qx "$node"
}

v0152_remote_file() {
  local file="$1"
  local timeout="${2:-240}"
  python3 "$V0152_ROOT/tools/gui_link.py" run-file \
    --file "$V0152_ROOT/tools/$file" \
    --allow-remote-exec --timeout "$timeout"
}
