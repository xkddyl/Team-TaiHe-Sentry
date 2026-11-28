#!/usr/bin/env bash
set -euo pipefail
ROOT="/home/xkddyl/RoboMaster/Sentinel/sentryusd/Sentry/Sentry/urdf/Sentry_fixed_2/mid360_specialist_20261106/generated/S-ROS-FUSION-01-V015-3"
HEADLESS_LOG="$(cat "$ROOT/headless_runs/LATEST" 2>/dev/null)/kit_console.log"
ROS_LOG="$ROOT/runs/ros2/current.log"
echo "Following:"
echo "  $HEADLESS_LOG"
echo "  $ROS_LOG"
exec tail -n 80 -F "$HEADLESS_LOG" "$ROS_LOG"
