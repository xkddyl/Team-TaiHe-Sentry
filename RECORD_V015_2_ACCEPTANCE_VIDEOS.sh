#!/usr/bin/env bash
set -euo pipefail
ROOT="/home/xkddyl/RoboMaster/Sentinel/sentryusd/Sentry/Sentry/urdf/Sentry_fixed_2/mid360_specialist_20261106/generated/S-ROS-FUSION-01-V015-3"
source "$ROOT/tools/v015_3_common.sh"
cd "$ROOT"
mode="$(python3 -c 'import json; print(json.load(open("runtime/mode.json"))["mode"])')"
case "$mode" in
  fusion|acceptance|recording|gui_inspection) ;;
  *) echo "Fusion video requires camera-enabled mode (current=$mode)" >&2; exit 2 ;;
esac
v0152_source_ros
duration="${V0152_RECORD_SECONDS:-50}"
output="$ROOT/videos/V015_3_HEADLESS_CAMERA_LIDAR_FUSION_FINAL.mp4"
python3 tools/v015_2_fusion_video_recorder.py \
  --duration "$duration" --output "$output" &
recorder=$!

run_command() {
  timeout "$1" ros2 topic pub -r 10 /sentry/cmd_vel \
    geometry_msgs/msg/Twist "$2" >/dev/null 2>&1 || true
}
run_command 7 "{linear: {x: 0.2, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}"
run_command 2 "{linear: {x: 0.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}"
run_command 7 "{linear: {x: -0.2, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}"
run_command 2 "{linear: {x: 0.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}"
run_command 7 "{linear: {x: 0.3, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}"
run_command 8 "{linear: {x: 0.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}"
wait "$recorder"
ln -sfn V015_3_HEADLESS_CAMERA_LIDAR_FUSION_FINAL.mp4 \
  videos/V015_3_CAMERA_LIDAR_DYNAMIC_PROJECTION.mp4
ln -sfn V015_3_HEADLESS_CAMERA_LIDAR_FUSION_FINAL.mp4 \
  videos/V015_3_FULL_SYSTEM_ACCEPTANCE.mp4
python3 tools/validate_v015_2_fusion_video.py
