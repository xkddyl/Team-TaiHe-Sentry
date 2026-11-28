#!/usr/bin/env bash
set -euo pipefail
ROOT="/home/xkddyl/RoboMaster/Sentinel/sentryusd/Sentry/Sentry/urdf/Sentry_fixed_2/mid360_specialist_20261106/generated/S-ROS-FUSION-01-V015-3"
source "$ROOT/tools/v015_3_common.sh"
v0152_source_ros
cd "$ROOT"
mode="$(python3 -c 'import json; print(json.load(open("runtime/mode.json"))["mode"])' 2>/dev/null || echo none)"
case "$mode" in
  fusion|acceptance|recording|gui_inspection) ;;
  *)
    echo "Projection test requires a camera-enabled mode (current=$mode)" >&2
    exit 2
    ;;
esac
python3 tools/run_v014_3v3_projection_acceptance.py
python3 tools/run_v014_2_dynamic_fusion_test.py --session "${V0152_FUSION_SESSION:-session_002}"
