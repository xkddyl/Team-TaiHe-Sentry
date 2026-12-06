#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
source "$ROOT/tools/v015_3_common.sh"
cd "$ROOT"
if v0152_pid_alive "$V0152_RUNTIME/rviz.pid"; then
  echo "V015.3 RViz already RUNNING"
  exit 0
fi
v0152_source_ros
setsid rviz2 -d config/S_ROS_FUSION_01_V015.rviz --ros-args -p use_sim_time:=true \
  > runtime/rviz.log 2>&1 &
echo $! > runtime/rviz.pid
echo "V015.3 RViz started as PID $!"
