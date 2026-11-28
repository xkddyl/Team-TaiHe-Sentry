#!/usr/bin/env bash
set -euo pipefail
ROOT="/home/xkddyl/RoboMaster/Sentinel/sentryusd/Sentry/Sentry/urdf/Sentry_fixed_2/mid360_specialist_20261106/generated/S-ROS-FUSION-01-V015-3"
source "$ROOT/tools/v014_common.sh"
cd "$ROOT"
v014_source_ros_env
v014_source_workspace
with_soak=0
[[ "${1:-}" == "--with-soak" ]] && with_soak=1
"$ROOT/CHECK_V015_STATUS.sh"
python3 tools/run_v015_mapping_route.py
python3 tools/run_v015_evaluation.py --duration 5 --max-delta 0.20
"$ROOT/RUN_V015_LOOP_CLOSURE_TEST.sh"
"$ROOT/SAVE_V015_MAP.sh"
"$ROOT/RUN_V015_LOCALIZATION.sh"
python3 tools/run_v015_high_speed_slam.py
python3 tools/probe_v015_gimbal_coverage.py --quick --output COVERAGE.json
python3 tools/audit_tf_tree.py
python3 tools/audit_imu.py
"$ROOT/LOAD_V015_MAP.sh" > "$ROOT/runs/final/LOAD_ACCEPTED_MAP.log"
if [[ "$with_soak" == "1" ]]; then
  python3 tools/run_v015_soak.py --duration 600
fi
"$ROOT/CHECK_V015_STATUS.sh"
python3 tools/finalize_v015_acceptance.py
python3 tools/generate_night_acceptance.py

