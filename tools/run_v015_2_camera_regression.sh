#!/usr/bin/env bash
set -euo pipefail
ROOT="/home/xkddyl/RoboMaster/Sentinel/sentryusd/Sentry/Sentry/urdf/Sentry_fixed_2/mid360_specialist_20261106/generated/S-ROS-FUSION-01-V015-3"
source "$ROOT/tools/v015_2_common.sh"
cd "$ROOT"
v0152_source_ros
mkdir -p runs/camera_performance

for index in 1 2 3; do
  "$ROOT/scripts/legacy/STOP_V015_2_ALL.sh" >"runtime/cold_stop_${index}.log" 2>&1
  "$ROOT/scripts/legacy/START_V015_2_HEADLESS_FUSION.sh" \
    >"runtime/cold_start_${index}.log" 2>&1
  python3 tools/run_v015_2_camera_throughput.py \
    --duration 20 --label "cold_start_${index}"
done

for index in 1 2 3 4 5; do
  python3 tools/gui_link.py run-file \
    --file tools/stop_v014_timeline.py --allow-remote-exec --timeout 60
  sleep 2
  python3 tools/gui_link.py run-file \
    --file tools/play_v014_timeline.py --allow-remote-exec --timeout 60
  sleep 8
  python3 tools/run_v015_2_camera_throughput.py \
    --duration 10 --label "stop_play_${index}"
done

for index in 1 2 3; do
  python3 tools/v014_runtime.py stop-ros \
    >"runtime/restart_${index}.json" 2>&1
  ./START_V015_2_HEADLESS_FUSION.sh \
    >"runtime/restart_fusion_${index}.log" 2>&1
  python3 tools/run_v015_2_camera_throughput.py \
    --duration 20 --label "ros_restart_${index}"
done

python3 tools/aggregate_v015_2_camera_regression.py
