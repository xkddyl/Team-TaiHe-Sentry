#!/usr/bin/env bash
set -euo pipefail
ROOT="/home/xkddyl/RoboMaster/Sentinel/sentryusd/Sentry/Sentry/urdf/Sentry_fixed_2/mid360_specialist_20261106/generated/S-ROS-FUSION-01-V015-3"
source "$ROOT/tools/v014_common.sh"
v014_source_ros_env
v014_source_workspace
ros2 service call /sentry/slam/load_map std_srvs/srv/Trigger "{}"

