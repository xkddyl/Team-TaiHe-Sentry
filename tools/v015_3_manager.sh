#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "$ROOT/tools/v015_3_common.sh"
cd "$ROOT"
v0152_prepare

usage() {
  echo "Usage: $0 {start MODE|stop|status}"
  echo "MODE: mapping, fusion, acceptance, recording, gui_inspection"
}

mode_values() {
  case "$1" in
    mapping)
      printf '%s %s %s %s\n' 0 1 0 headless
      ;;
    fusion)
      printf '%s %s %s %s\n' 1 1 1 headless
      ;;
    acceptance)
      printf '%s %s %s %s\n' 1 1 1 headless
      ;;
    recording)
      printf '%s %s %s %s\n' 1 1 1 headless
      ;;
    gui_inspection)
      printf '%s %s %s %s\n' 1 1 1 gui
      ;;
    *)
      echo "Unknown mode: $1" >&2
      exit 2
      ;;
  esac
}

stop_project_compute() {
  source "$ROOT/tools/v015_3_common.sh"
  v0152_source_ros
  local active_before_stop=0
  local stop_confirmation_ok=1
  local stop_confirmation_status="NOT_APPLICABLE_NO_ACTIVE_COMPUTE"
  if v0152_port_open \
    || v0152_pid_alive "$V0152_RUNTIME/isaac.pid" \
    || v0152_pid_alive "$V0152_RUNTIME/ros2_launch.pid"; then
    active_before_stop=1
    stop_confirmation_status="NOT_CONFIRMED"
  fi
  timeout 5 ros2 topic pub --once /sentry/cmd_vel geometry_msgs/msg/Twist \
    '{linear: {x: 0.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}' \
    >/dev/null 2>&1 || true
  current_mode="none"
  if [[ -f "$V0152_RUNTIME/mode.json" ]]; then
    current_mode="$(python3 -c 'import json,sys; print(json.load(open(sys.argv[1]))["mode"])' "$V0152_RUNTIME/mode.json" 2>/dev/null || echo none)"
  fi
  if [[ "$current_mode" == "mapping" ]] \
    && timeout 5 ros2 service list 2>/dev/null | grep -qx '/sentry/slam/save_map'; then
    timeout 20 ros2 service call /sentry/slam/save_map std_srvs/srv/Trigger '{}' \
      >"$V0152_RUNTIME/stop_map_save.json" 2>&1 || true
  else
    python3 - "$V0152_RUNTIME/stop_map_save_skipped.json" "$current_mode" <<'PY'
import json
import sys
from datetime import datetime, timezone
path, mode = sys.argv[1:]
open(path, "w", encoding="utf-8").write(json.dumps({
    "status": "FORMAL_MAP_SAVE_SKIPPED_FOR_NON_MAPPING_MODE",
    "mode": mode,
    "timestamp_utc": datetime.now(timezone.utc).isoformat(),
}, indent=2) + "\n")
PY
  fi
  if [[ "$active_before_stop" == "1" ]] \
    && v0152_pid_alive "$V0152_RUNTIME/ros2_launch.pid"; then
    if timeout 18 python3 tools/confirm_motion_stop.py \
      --output "$V0152_RUNTIME/stop_confirmation.json" \
      >"$V0152_RUNTIME/stop_confirmation.log" 2>&1; then
      stop_confirmation_status="STOP_CONFIRMED"
    else
      stop_confirmation_ok=0
      stop_confirmation_status="STOP_CONFIRMATION_UNAVAILABLE_OR_FAILED"
    fi
  elif [[ "$active_before_stop" == "1" ]]; then
    stop_confirmation_ok=0
    stop_confirmation_status="STOP_CONFIRMATION_UNAVAILABLE_NO_ROS_PROCESS"
  fi
  if v0152_pid_alive "$V0152_RUNTIME/recording.pid"; then
    recording_pid="$(tr -dc '0-9' < "$V0152_RUNTIME/recording.pid")"
    if v0152_pid_owned_by_project "$recording_pid"; then
      kill -TERM "$recording_pid" 2>/dev/null || true
      for _ in $(seq 1 20); do
        kill -0 "$recording_pid" 2>/dev/null || break
        sleep 0.5
      done
    fi
  fi
  touch "$V0152_RUNTIME/motion_stop.request"
  python3 tools/v014_runtime.py stop-rviz \
    >"$V0152_RUNTIME/stop_rviz.json" 2>&1 || true
  python3 tools/v014_runtime.py stop-ros \
    >"$V0152_RUNTIME/stop_ros.json" 2>&1 || true
  if v0152_pid_alive "$V0152_RUNTIME/motion_watch.pid"; then
    pid="$(tr -dc '0-9' < "$V0152_RUNTIME/motion_watch.pid")"
    if v0152_pid_owned_by_project "$pid"; then
      kill -TERM "$pid" 2>/dev/null || true
    fi
  fi
  rm -f "$V0152_RUNTIME/motion_stop.request"
  if v0152_pid_alive "$V0152_RUNTIME/isaac.pid"; then
    pid="$(tr -dc '0-9' < "$V0152_RUNTIME/isaac.pid")"
    if v0152_pid_owned_by_project "$pid"; then
      kill -INT "$pid" 2>/dev/null || true
      for _ in $(seq 1 60); do
        kill -0 "$pid" 2>/dev/null || break
        sleep 0.5
      done
      if kill -0 "$pid" 2>/dev/null; then
        kill -TERM "$pid" 2>/dev/null || true
        sleep 3
      fi
      if kill -0 "$pid" 2>/dev/null; then
        kill -KILL "$pid" 2>/dev/null || true
      fi
    fi
  fi
  rm -f "$V0152_RUNTIME/isaac.pid" "$V0152_RUNTIME/ros2_launch.pid"
  local processes_stopped=1
  if v0152_port_open; then
    processes_stopped=0
  fi
  python3 - "$V0152_RUNTIME/stop_receipt.json" \
    "$active_before_stop" "$stop_confirmation_ok" \
    "$stop_confirmation_status" "$processes_stopped" <<'PY'
import json
import sys
from datetime import datetime, timezone
path, active, confirmed, confirmation_status, stopped = sys.argv[1:]
active = active == "1"
confirmed = confirmed == "1"
stopped = stopped == "1"
payload = {
    "schema": "TAIHE-SENTRY-V0153-STOP-RECEIPT-001",
    "generated_at": datetime.now(timezone.utc).isoformat(),
    "active_compute_before_stop": active,
    "stop_confirmation_status": confirmation_status,
    "stop_confirmation_ok": confirmed if active else None,
    "project_processes_stopped": stopped,
    "status": (
        "STOPPED"
        if stopped and (confirmed or not active)
        else "STOP_FAILED"
    ),
}
open(path, "w", encoding="utf-8").write(
    json.dumps(payload, indent=2) + "\n"
)
PY
  if [[ "$processes_stopped" != "1" ]] || [[ "$stop_confirmation_ok" != "1" ]]; then
    return 1
  fi
}

start_mode() {
  local mode="$1"
  read -r enable_fusion enable_slam enable_sync backend <<<"$(mode_values "$mode")"
  local reuse_isaac=0
  if v0152_port_open; then
    if [[ -f "$V0152_RUNTIME/mode.json" ]]; then
      current="$(python3 -c 'import json,sys; print(json.load(open(sys.argv[1]))["mode"])' "$V0152_RUNTIME/mode.json")"
      if [[ "$current" == "$mode" ]] && v0152_pid_alive "$V0152_RUNTIME/isaac.pid"; then
        reuse_isaac=1
        echo "Reusing V015.3 mode $mode Isaac instance"
      else
        current_pid="$(tr -dc '0-9' < "$V0152_RUNTIME/isaac.pid" 2>/dev/null || true)"
        if [[ -z "$current_pid" ]] || ! v0152_pid_owned_by_project "$current_pid"; then
          echo "Port 8226 is already owned; stop the active mode first" >&2
          exit 3
        fi
        echo "Switching V015.3 mode $current -> $mode safely"
        stop_project_compute
        sleep 2
      fi
    else
      echo "Port 8226 is already owned; stop the active mode first" >&2
      exit 3
    fi
  fi

  v0152_write_mode "$mode" "$backend"
  mkdir -p "$V0152_RUNS/headless_validation" "$V0152_RUNS/ros2"
  if [[ "$reuse_isaac" == "0" ]]; then
    if [[ "$backend" == "headless" ]]; then
      setsid bash -lc "cd '$ROOT' && exec tools/launch_headless.sh" \
        >"$V0152_RUNTIME/headless_launcher.stdout" 2>&1 &
    else
      setsid bash -lc "cd '$ROOT' && exec tools/launch_gui.sh" \
        >"$V0152_RUNTIME/gui_launcher.stdout" 2>&1 &
    fi
    launcher=$!
    printf '%s\n' "$launcher" > "$V0152_RUNTIME/isaac.pid"
    for _ in $(seq 1 300); do
      if v0152_port_open; then
        break
      fi
      kill -0 "$launcher" 2>/dev/null || {
        tail -160 "$V0152_RUNTIME/headless_launcher.stdout" >&2 || true
        tail -160 "$V0152_RUNTIME/gui_launcher.stdout" >&2 || true
        exit 1
      }
      sleep 1
    done
    v0152_port_open || {
      echo "Isaac Sim server did not become ready" >&2
      exit 1
    }

    if [[ "$backend" == "headless" ]]; then
      v0152_remote_file configure_v015_2_headless.py 60 \
        | tee "$V0152_RUNS/headless_validation/HEADLESS_SETTINGS.log"
    fi
    v0152_remote_file open_v015_2_headless_scene.py 300 \
      | tee "$V0152_RUNS/headless_validation/OPEN.log"
  fi

  v0152_source_ros
  mkdir -p "$V0152_RUNS/ros2"
  setsid bash -lc \
    "cd '$ROOT' && source /opt/ros/jazzy/setup.bash && source ros2_ws/install/setup.bash && export ROS_DOMAIN_ID=57 RMW_IMPLEMENTATION=rmw_fastrtps_cpp && exec ros2 launch sentry_fusion v013_fusion.launch.py enable_fusion:=$enable_fusion enable_slam:=$enable_slam enable_sync:=$enable_sync" \
    >"$V0152_RUNS/ros2/current.log" 2>&1 &
  printf '%s\n' "$!" > "$V0152_RUNTIME/ros2_launch.pid"

  setsid python3 tools/v014_watch.py >"$V0152_RUNTIME/watch.log" 2>&1 &
  printf '%s\n' "$!" > "$V0152_RUNTIME/motion_watch.pid"

  for _ in $(seq 1 60); do
    if { [[ "$enable_slam" == "0" ]] || v0152_ros_node_exists /sentry_slam; } \
      && { [[ "$enable_fusion" == "0" ]] || v0152_ros_node_exists /sentry_fusion; } \
      && v0152_ros_node_exists /v014_motion_runtime; then
      break
    fi
    sleep 1
  done
  if [[ "$mode" == "recording" ]]; then
    setsid python3 tools/v015_2_fusion_video_recorder.py \
      --duration "${V0152_RECORD_SECONDS:-120}" \
      --output "${V0152_RECORD_OUTPUT:-$V0152_ROOT/videos/V015_3_HEADLESS_CAMERA_LIDAR_FUSION.mp4}" \
      >"$V0152_RUNTIME/recording.log" 2>&1 &
    printf '%s\n' "$!" > "$V0152_RUNTIME/recording.pid"
  fi
  if [[ "$mode" == "gui_inspection" ]]; then
    "$ROOT/OPEN_V015_3_RVIZ.sh"
  fi
  status_rc=1
  for _ in $(seq 1 30); do
    if "$ROOT/CHECK_V015_3_STATUS.sh" \
      >"$V0152_RUNS/headless_validation/START_CHECK.txt" 2>&1; then
      status_rc=0
      break
    fi
    # Startup can complete the ROS graph several seconds after all launch
    # processes exist. Reuse the same instance and wait for the actual topics.
    sleep 2
  done
  cat "$V0152_RUNS/headless_validation/START_CHECK.txt"
  if [[ "$status_rc" -ne 0 ]]; then
    echo "V015.3 start reached a persistent degraded state" >&2
    return 1
  fi
}

case "${1:-}" in
  start)
    [[ $# -eq 2 ]] || { usage; exit 2; }
    start_mode "$2"
    ;;
  stop)
    stop_project_compute
    echo "V015.3 project-owned compute stopped"
    ;;
  status)
    exec "$ROOT/CHECK_V015_3_STATUS.sh" --json
    ;;
  *)
    usage
    exit 2
    ;;
esac
