#!/usr/bin/env bash
set -euo pipefail
ROOT="/home/xkddyl/RoboMaster/Sentinel/sentryusd/Sentry/Sentry/urdf/Sentry_fixed_2/mid360_specialist_20261106/generated/S-ROS-FUSION-01-V015-3"
source "$ROOT/tools/v014_common.sh"
cd "$ROOT"
v014_source_ros_env
v014_source_workspace
mkdir -p "$ROOT/runs/v014_3v3_full"
./START_V014_2_ALL.sh --play | tee "$ROOT/runs/v014_3v3_full/start.log"
python3 tools/run_v014_3v3_calibration_validation.py \
  | tee "$ROOT/runs/v014_3v3_full/CALIBRATION.json"
python3 tools/gui_link.py run-file --file tools/stop_v014_timeline.py \
  --allow-remote-exec > "$ROOT/runs/v014_3v3_full/timeline_stop.log"
sleep 3
python3 tools/gui_link.py run-file --file tools/play_v014_timeline.py \
  --allow-remote-exec > "$ROOT/runs/v014_3v3_full/timeline_play.log"
sleep 15
python3 tools/gui_link.py run-file \
  --file tools/static_v014_3v3_acceptance.py \
  --allow-remote-exec --timeout 60 \
  | tee "$ROOT/runs/v014_3v3_full/STATIC.json"
python3 tools/run_v014_3v3_drive_acceptance.py \
  | tee "$ROOT/runs/v014_3v3_full/DRIVE.json"
python3 tools/gui_link.py run-file --file tools/stop_v014_timeline.py \
  --allow-remote-exec > "$ROOT/runs/v014_3v3_full/sensor_timeline_stop.log"
sleep 3
python3 tools/gui_link.py run-file --file tools/play_v014_timeline.py \
  --allow-remote-exec > "$ROOT/runs/v014_3v3_full/sensor_timeline_play.log"
sleep 15
python3 tools/run_v014_3v3_sensor_acceptance.py \
  | tee "$ROOT/runs/v014_3v3_full/SENSORS.json"
python3 tools/run_v014_3v3_projection_acceptance.py \
  | tee "$ROOT/runs/v014_3v3_full/PROJECTION.json"
python3 tools/run_v014_3v3_performance.py --duration 30 \
  | tee "$ROOT/runs/v014_3v3_full/PERFORMANCE.json"
./RUN_V014_2_BAG_REPLAY_ACCEPTANCE.sh \
  | tee "$ROOT/runs/v014_3v3_full/BAG_REPLAY.json"
mkdir -p "$ROOT/runs/v014_3v3" "$ROOT/runs/lidar_camera_projection"
python3 tools/gui_link.py run-file \
  --file tools/capture_v014_viewport.py \
  --allow-remote-exec --timeout 120 \
  > "$ROOT/runs/v014_3v3_full/ISAAC_CAPTURE.log"
./tools/capture_v014_rviz.sh \
  "$ROOT/runs/lidar_camera_projection/RVIZ_FINAL.png"
scrot -o "$ROOT/runs/lidar_camera_projection/FULLSCREEN_FINAL.png"
./CHECK_V014_2_STATUS.sh | tee "$ROOT/runs/v014_3v3_full/STATUS.txt"
v014_log "V014 3V3 full acceptance PASS"
