#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
HEADLESS_LOG="$(cat "$ROOT/headless_runs/LATEST" 2>/dev/null)/kit_console.log"
ROS_LOG="$ROOT/runs/ros2/current.log"
echo "Following:"
echo "  $HEADLESS_LOG"
echo "  $ROS_LOG"
exec tail -n 80 -F "$HEADLESS_LOG" "$ROS_LOG"
