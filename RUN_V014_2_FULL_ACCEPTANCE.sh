#!/usr/bin/env bash
set -euo pipefail
ROOT="/home/xkddyl/RoboMaster/Sentinel/sentryusd/Sentry/Sentry/urdf/Sentry_fixed_2/mid360_specialist_20261106/generated/S-ROS-FUSION-01-V015-3"
source "$ROOT/tools/v014_common.sh"
cd "$ROOT"
with_soak=0
for arg in "$@"; do
  case "$arg" in
    --with-soak) with_soak=1 ;;
    --help)
      echo "Usage: $0 [--with-soak]"
      exit 0
      ;;
    *)
      v014_error "Unknown option: $arg"
      exit 2
      ;;
  esac
done

./START_V014_2_ALL.sh --play | tee "$ROOT/runs/v014_1_full_start.log"
v014_source_ros_env
v014_source_workspace
mkdir -p "$ROOT/runs/v014_1_full"
./CHECK_V014_2_STATUS.sh | tee "$ROOT/runs/v014_1_full/STATUS_BEFORE.txt"
./STOP_V014_ALL.sh > "$ROOT/runs/v014_1_full/STOP_BEFORE_STATIC.json"
python3 tools/gui_link.py run-file \
  --file tools/static_v014_3v3_acceptance.py \
  --allow-remote-exec --timeout 90 \
  | tee "$ROOT/runs/v014_1_full/STATIC_CONTACT.json"
./START_V014_2_ALL.sh --play \
  | tee "$ROOT/runs/v014_1_full/RESTART_AFTER_STATIC.log"
./RUN_V014_2_SPEED_TEST.sh | tee "$ROOT/runs/v014_1_full/SPEED.json"
python3 tools/run_v014_1_swerve_dynamic_test.py \
  --run-seconds 3.0 --align-timeout 15 \
  | tee "$ROOT/runs/v014_1_full/SWERVE_DYNAMIC.json"
./RUN_V014_2_PROJECTION_TEST.sh \
  | tee "$ROOT/runs/v014_1_full/PROJECTION.json"
./RUN_V014_2_FUSION_TEST.sh --speed 0.5 --run-seconds 3.0 \
  | tee "$ROOT/runs/v014_1_full/HIGH_SPEED_FUSION.json"
python3 tools/run_v014_3v3_performance.py --duration 30 \
  | tee "$ROOT/runs/v014_1_full/PERFORMANCE.json"
python3 tools/analyze_v014_1_fov.py \
  | tee "$ROOT/runs/v014_1_full/FOV.json"
python3 tools/plot_v014_1_results.py
if [[ "$with_soak" == "1" ]]; then
  python3 tools/run_v014_soak.py --duration 600 \
    | tee "$ROOT/runs/v014_1_full/SOAK_600.json"
fi
./CHECK_V014_2_STATUS.sh | tee "$ROOT/runs/v014_1_full/STATUS_AFTER.txt"
v014_log "V014.1 full acceptance completed"
