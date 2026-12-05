#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$ROOT/tools/v015_3_common.sh"
cd "$ROOT"
v0152_source_ros

json_mode=0
[[ "${1:-}" == "--json" ]] && json_mode=1

mode="unknown"
backend="none"
if [[ -f "$V0152_RUNTIME/mode.json" ]]; then
  mode="$(python3 -c 'import json,sys; print(json.load(open(sys.argv[1]))["mode"])' "$V0152_RUNTIME/mode.json")"
  backend="$(python3 -c 'import json,sys; print(json.load(open(sys.argv[1]))["backend"])' "$V0152_RUNTIME/mode.json")"
fi

owned_pids=()
for pid_file in isaac.pid ros2_launch.pid motion_watch.pid rviz.pid camera_monitor.pid recording.pid; do
  path="$V0152_RUNTIME/$pid_file"
  if v0152_pid_alive "$path"; then
    pid="$(tr -dc '0-9' < "$path")"
    if v0152_pid_owned_by_project "$pid"; then
      owned_pids+=("$pid_file=$pid")
    fi
  fi
done

port_open=0
v0152_port_open && port_open=1 || true
stage=""
timeline=false
if [[ "$port_open" == "1" ]]; then
  status_output="$(python3 tools/gui_link.py status 2>&1 || true)"
  stage="$(STATUS_OUTPUT="$status_output" python3 - <<'PY'
import json
import os
import re
text = os.environ.get("STATUS_OUTPUT", "")
start = text.find("{")
try:
    rendered = json.loads(text[start:]).get("output", "") if start >= 0 else ""
except json.JSONDecodeError:
    rendered = text
match = re.search(r"STAGE: (.+)", rendered)
print(match.group(1).strip() if match else "")
PY
)"
  grep -q 'TIMELINE: True' <<<"$status_output" && timeline=true || true
fi

if (( ${#owned_pids[@]} == 0 )) && [[ "$port_open" == "0" ]]; then
  nodes=""
  topics=""
else
  nodes="$(ros2 node list --no-daemon --spin-time 5 2>/dev/null || true)"
  topics="$(ros2 topic list --no-daemon --spin-time 3 2>/dev/null || true)"
fi
gpu="$(nvidia-smi --query-gpu=memory.used,memory.total,utilization.gpu,temperature.gpu --format=csv,noheader 2>/dev/null || true)"

required=(
  /clock
  /sentry/lidar/points
  /sentry/imu
  /sentry/joint_states
  /sentry/odom
  /tf
)
if [[ "$mode" != "mapping" ]]; then
  required+=(
    /sentry/camera/image_raw
    /sentry/camera/camera_info
    /sentry/fusion/lidar_projection/image
    /sentry/fusion/projection_only/image
    /sentry/fusion/sparse_depth/image
    /sentry/fusion/sparse_depth/mask
    /sentry/fusion/colored_points
    /sentry/fusion/camera_visible_points
    /sentry/fusion/camera_preview/image
    /sentry/fusion/camera_preview/camera_info
    /sentry/fusion/lidar_projection/stats
  )
fi

checks=()
missing_topics=()
present_topics=0
for topic in "${required[@]}"; do
  if grep -Fqx "$topic" <<<"$topics"; then
    checks+=("PASS $topic")
    present_topics=$((present_topics + 1))
  else
    checks+=("MISSING $topic")
    missing_topics+=("$topic")
  fi
done
missing_nodes=()
mode_contract_ok=1
required_nodes=(/v014_play_epoch_watcher /v014_motion_runtime /sentry_slam
  /sentry_slam_preprocess /sentry_tf_timestamp_bridge)
if [[ "$mode" != "mapping" ]]; then
  required_nodes+=(/sentry_fusion /sentry_sensor_sync_monitor)
fi
for node in "${required_nodes[@]}"; do
  if grep -Fqx "$node" <<<"$nodes"; then
    checks+=("PASS $node")
  else
    checks+=("MISSING $node")
    missing_nodes+=("$node")
  fi
done
if [[ "$mode" == "mapping" ]]; then
  camera_publishers="$(
    timeout 5 ros2 topic info /sentry/camera/image_raw 2>/dev/null \
      | awk '/Publisher count:/{print $3; exit}' || true
  )"
  if [[ "${camera_publishers:-0}" =~ ^[0-9]+$ ]] \
    && (( camera_publishers > 0 )); then
    checks+=("FAIL camera unexpectedly enabled in mapping mode")
    mode_contract_ok=0
  elif [[ "$camera_publishers" != "0" ]]; then
    checks+=("MISSING camera publisher count in mapping mode")
    mode_contract_ok=0
  else
    checks+=(
      "PASS camera disabled in mapping mode (publisher count: ${camera_publishers:-0})"
    )
  fi
fi

if (( ${#owned_pids[@]} == 0 )) && [[ "$port_open" == "0" ]]; then
  overall="STOPPED"
elif [[ "$port_open" == "1" && "$timeline" == "true" ]] \
  && (( ${#missing_topics[@]} == 0 && ${#missing_nodes[@]} == 0 && mode_contract_ok == 1 )); then
  overall="RUNNING"
elif (( ${#owned_pids[@]} > 0 )) && (( present_topics > 0 )); then
  overall="DEGRADED"
elif (( ${#owned_pids[@]} > 0 )); then
  overall="STARTING"
elif [[ "$port_open" == "1" ]]; then
  overall="ERROR"
else
  overall="STOPPING"
fi

python3 - "$json_mode" "$mode" "$backend" "$port_open" "$timeline" "$stage" "$gpu" "$overall" "${owned_pids[@]}" -- "${checks[@]}" <<'PY'
import json
import sys
from datetime import datetime, timezone
json_mode = int(sys.argv[1])
mode, backend, port_open, timeline, stage, gpu, overall = sys.argv[2:9]
rest = sys.argv[9:]
separator = rest.index("--")
owned_pids = rest[:separator]
checks = rest[separator + 1:]
payload = {
    "schema": "S-ROS-FUSION-01-V015-3-STATUS-002",
    "timestamp_utc": datetime.now(timezone.utc).isoformat(),
    "mode": mode,
    "backend": backend,
    "server_listening": port_open == "1",
    "timeline_playing": timeline == "true",
    "stage": stage,
    "gpu": gpu,
    "owned_processes": owned_pids,
    "checks": checks,
    "overall": overall,
}
if json_mode:
    print(json.dumps(payload, indent=2))
else:
    print(
        f"V015.3 mode={mode} backend={backend} "
        f"overall={payload['overall']}"
    )
    print(f"stage={stage or '(not running)'}")
    print(f"gpu={gpu}")
    print("\n".join(checks))
raise SystemExit(0 if overall in {"RUNNING", "STOPPED"} else 1)
PY
