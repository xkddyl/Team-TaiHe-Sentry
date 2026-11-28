#!/usr/bin/env bash
set -euo pipefail
ROOT="/home/xkddyl/RoboMaster/Sentinel/sentryusd/Sentry/Sentry/urdf/Sentry_fixed_2/mid360_specialist_20261106/generated/S-ROS-FUSION-01-V015-3"
cd "$ROOT"
source tools/v014_common.sh
v014_source_ros_env
v014_source_workspace
python3 tools/run_v015_mapping_route.py
python3 tools/run_v015_evaluation.py --duration 30 --max-delta 0.20

