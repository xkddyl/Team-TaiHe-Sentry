#!/usr/bin/env bash
set -euo pipefail

ROOT="/home/xkddyl/RoboMaster/Sentinel/sentryusd/Sentry/Sentry/urdf/Sentry_fixed_2/mid360_specialist_20261106/generated/S-ROS-FUSION-01-V015-3"
source "$ROOT/tools/v014_common.sh"
cd "$ROOT"
xset dpms force on 2>/dev/null || true
xdotool mousemove_relative 1 0 2>/dev/null || true
./START_V014_ALL.sh --play
v014_source_ros_env
v014_source_workspace
mkdir -p "$V014_RUNS/v014_demo"
python3 tools/run_v014_runtime_acceptance.py \
  | tee "$V014_RUNS/v014_demo/DEMO_RESULT.json"
v014_log "V014 remains RUNNING after the demo"
