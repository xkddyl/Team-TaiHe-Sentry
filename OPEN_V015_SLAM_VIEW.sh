#!/usr/bin/env bash
set -euo pipefail
ROOT="/home/xkddyl/RoboMaster/Sentinel/sentryusd/Sentry/Sentry/urdf/Sentry_fixed_2/mid360_specialist_20261106/generated/S-ROS-FUSION-01-V015-3"
source "$ROOT/tools/v014_common.sh"
v014_source_ros_env
v014_source_workspace
if pgrep -af 'rviz2.*S_ROS_FUSION_01_V015.rviz' >/dev/null; then
  exit 0
fi
setsid rviz2 -d "$ROOT/config/S_ROS_FUSION_01_V015.rviz" --ros-args -p use_sim_time:=true >"$ROOT/runtime/rviz_slam.log" 2>&1 &

