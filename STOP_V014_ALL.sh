#!/usr/bin/env bash
set -euo pipefail

ROOT="/home/xkddyl/RoboMaster/Sentinel/sentryusd/Sentry/Sentry/urdf/Sentry_fixed_2/mid360_specialist_20261106/generated/S-ROS-FUSION-01-V015-3"
source "$ROOT/tools/v014_common.sh"
cd "$ROOT"
v014_prepare_runtime

stop_isaac=0
stop_rviz=0
for arg in "$@"; do
  case "$arg" in
    --all) stop_isaac=1; stop_rviz=1 ;;
    --isaac) stop_isaac=1 ;;
    --rviz) stop_rviz=1 ;;
    *)
      v014_error "Unknown option: $arg"
      exit 2
      ;;
  esac
done

v014_source_ros_env
v014_source_workspace
touch "$V014_RUNTIME/motion_stop.request"
python3 tools/v014_runtime.py stop-ros
for _ in $(seq 1 20); do
  if ! ros2 node list --no-daemon --spin-time 1 2>/dev/null \
    | grep -qx '/v014_motion_runtime'; then
    break
  fi
  sleep 0.25
done
python3 - "$V014_RUNTIME/motion_stop.request" <<'PY'
from pathlib import Path
import sys
Path(sys.argv[1]).unlink(missing_ok=True)
PY
rm -f "$V014_RUNTIME"/ros2_launch.pid \
  "$V014_RUNTIME"/fusion_launch.pid \
  "$V014_RUNTIME"/static_tf.pid \
  "$V014_RUNTIME"/motion_client.pid

if [[ "$stop_rviz" == "1" ]]; then
  python3 tools/v014_runtime.py stop-rviz >"$V014_RUNTIME/rviz_stop_all.json"
  rm -f "$V014_RUNTIME/rviz.pid"
fi

if [[ "$stop_isaac" == "1" ]]; then
  gui_pid="$(v014_gui_pid || true)"
  if [[ -n "$gui_pid" ]]; then
    command_line="$(tr '\0' ' ' < "/proc/$gui_pid/cmdline" 2>/dev/null || true)"
    if [[ "$command_line" == *"isaacsim.exp.full"* ]] \
      && [[ "$command_line" == *"port=8226"* ]]; then
      v014_log "Stopping dedicated Isaac Sim GUI PID $gui_pid"
      kill -INT "$gui_pid" 2>/dev/null || true
      for _ in $(seq 1 60); do
        kill -0 "$gui_pid" 2>/dev/null || break
        sleep 0.5
      done
      kill -0 "$gui_pid" 2>/dev/null && {
        v014_error "Dedicated Isaac Sim did not stop after SIGINT"
        exit 1
      }
    else
      v014_error "Port 8226 is not owned by the expected Isaac Sim process"
      exit 3
    fi
  fi
fi
v014_log "V014 processes stopped; RViz=$stop_rviz, Isaac=$stop_isaac"
