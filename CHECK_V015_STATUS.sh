#!/usr/bin/env bash
set -euo pipefail

ROOT="/home/xkddyl/RoboMaster/Sentinel/sentryusd/Sentry/Sentry/urdf/Sentry_fixed_2/mid360_specialist_20261106/generated/S-ROS-FUSION-01-V015-3"
source "$ROOT/tools/v014_common.sh"
v014_source_ros_env
v014_source_workspace

gui="$(python3 "$ROOT/tools/gui_link.py" status 2>&1 || true)"
nodes="$(ros2 node list --no-daemon --spin-time 5 2>/dev/null || true)"
topics="$(ros2 topic list --no-daemon --spin-time 3 2>/dev/null || true)"

checks=(
  "/sentry_fusion"
  "/sentry_slam_preprocess"
  "/sentry_slam"
  "/clock"
  "/sentry/slam/odom"
  "/sentry/slam/map_points"
  "/sentry/slam/status"
  "/sentry/fusion/sparse_depth/image"
  "/tf"
)

printf 'V015 status\n'
printf '%s\n' "$gui"
failed=0
for item in "${checks[@]}"; do
  source_text="$nodes
$topics"
  if grep -Fqx "$item" <<<"$source_text"; then
    printf 'PASS  %s\n' "$item"
  else
    printf 'FAIL  %s\n' "$item"
    failed=1
  fi
done
exit "$failed"

