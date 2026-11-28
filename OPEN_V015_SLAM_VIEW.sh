#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$ROOT/tools/v014_common.sh"
v014_source_ros_env
v014_source_workspace
if pgrep -af 'rviz2.*S_ROS_FUSION_01_V015.rviz' >/dev/null; then
  exit 0
fi
setsid rviz2 -d "$ROOT/config/S_ROS_FUSION_01_V015.rviz" --ros-args -p use_sim_time:=true >"$ROOT/runtime/rviz_slam.log" 2>&1 &

