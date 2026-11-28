#!/usr/bin/env bash
set -euo pipefail
ROOT="/home/xkddyl/RoboMaster/Sentinel/sentryusd/Sentry/Sentry/urdf/Sentry_fixed_2/mid360_specialist_20261106/generated/S-ROS-FUSION-01-V015-3"
source "$ROOT/tools/v015_3_common.sh"
cd "$ROOT"
if v0152_pid_alive "$V0152_RUNTIME/camera_monitor.pid"; then
  echo "V015.3 camera monitor already RUNNING"
  exit 0
fi
[[ -n "${DISPLAY:-}" ]] || {
  echo "No DISPLAY for camera monitor" >&2
  exit 2
}
v0152_source_ros
setsid python3 tools/v015_2_camera_monitor.py > runtime/camera_monitor.log 2>&1 &
echo $! > runtime/camera_monitor.pid
echo "V015.3 camera monitor started as PID $!"
