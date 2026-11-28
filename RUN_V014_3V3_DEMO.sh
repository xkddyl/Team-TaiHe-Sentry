#!/usr/bin/env bash
set -euo pipefail
ROOT="/home/xkddyl/RoboMaster/Sentinel/sentryusd/Sentry/Sentry/urdf/Sentry_fixed_2/mid360_specialist_20261106/generated/S-ROS-FUSION-01-V015-3"
source "$ROOT/tools/v014_common.sh"
cd "$ROOT"
mkdir -p "$ROOT/runs/v014_3v3_demo"
./START_V014_2_ALL.sh --play | tee "$ROOT/runs/v014_3v3_demo/start.log"
v014_source_ros_env
v014_source_workspace
python3 tools/gui_link.py run-file --file tools/stop_v014_timeline.py \
  --allow-remote-exec > "$ROOT/runs/v014_3v3_demo/timeline_stop.log"
sleep 3
python3 tools/gui_link.py run-file --file tools/play_v014_timeline.py \
  --allow-remote-exec > "$ROOT/runs/v014_3v3_demo/timeline_play.log"
sleep 15
python3 tools/run_v014_3v3_drive_acceptance.py \
  | tee "$ROOT/runs/v014_3v3_demo/DRIVE.json"
python3 tools/gui_link.py run-file --file tools/stop_v014_timeline.py \
  --allow-remote-exec > "$ROOT/runs/v014_3v3_demo/sensor_timeline_stop.log"
sleep 3
python3 tools/gui_link.py run-file --file tools/play_v014_timeline.py \
  --allow-remote-exec > "$ROOT/runs/v014_3v3_demo/sensor_timeline_play.log"
sleep 15
python3 tools/run_v014_3v3_sensor_acceptance.py \
  | tee "$ROOT/runs/v014_3v3_demo/SENSORS.json"
python3 tools/run_v014_3v3_projection_acceptance.py \
  | tee "$ROOT/runs/v014_3v3_demo/PROJECTION.json"
v014_log "V014 3V3 demo remains RUNNING"
