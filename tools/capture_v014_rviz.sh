#!/usr/bin/env bash
set -euo pipefail

OUTPUT="${1:-/home/xkddyl/RoboMaster/Sentinel/sentryusd/Sentry/Sentry/urdf/Sentry_fixed_2/mid360_specialist_20261106/generated/S-ROS-FUSION-01-V015-3/runs/v014_robot_model/RVIZ_AFTER_CONTROL.png}"
window_id="$(
  wmctrl -l \
    | awk '/S_ROS_FUSION_01_V014_2.rviz/ {print $1; exit}'
)"
[[ -n "$window_id" ]] || {
  echo "V014 RViz window not found" >&2
  exit 1
}
xdotool windowactivate "$window_id"
sleep 1
scrot -o -u "$OUTPUT"
