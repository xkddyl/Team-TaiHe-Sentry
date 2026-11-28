#!/usr/bin/env bash
set -euo pipefail
ROOT="/home/xkddyl/RoboMaster/Sentinel/sentryusd/Sentry/Sentry/urdf/Sentry_fixed_2/mid360_specialist_20261106/generated/S-ROS-FUSION-01-V015-3"
source "$ROOT/tools/v015_3_common.sh"
v0152_source_ros
cd "$ROOT"
mode="$(python3 -c 'import json; print(json.load(open("runtime/mode.json"))["mode"])' 2>/dev/null || echo none)"
[[ "$mode" == "mapping" ]] || {
  echo "SLAM motion matrix requires HEADLESS_MAPPING (current=$mode)" >&2
  exit 2
}
python3 tools/run_v015_2_slam_motion_matrix.py
