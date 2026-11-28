#!/usr/bin/env bash
set -euo pipefail

ROOT="/home/xkddyl/RoboMaster/Sentinel/sentryusd/Sentry/Sentry/urdf/Sentry_fixed_2/mid360_specialist_20261106/generated/S-ROS-FUSION-01-V015-3"
source "$ROOT/tools/v014_common.sh"
cd "$ROOT"
v014_source_ros_env
v014_source_workspace

DURATION="${1:-60}"
LABEL="${2:-joint_system}"
mkdir -p "$ROOT/bags" "$ROOT/runtime"
TIMESTAMP="$(date +%Y%m%d_%H%M%S)"
OUTPUT="$ROOT/bags/v014_1_${LABEL}_${TIMESTAMP}"

[[ ! -e "$OUTPUT" ]] || {
  v014_error "Refusing to overwrite bag: $OUTPUT"
  exit 2
}

available_kb="$(df -Pk "$ROOT" | awk 'NR==2 {print $4}')"
(( available_kb > 8 * 1024 * 1024 )) || {
  v014_error "Less than 8 GiB free; refusing to start recording"
  exit 3
}

topics=(
  /clock
  /sentry/cmd_vel
  /sentry/control_status
  /sentry/joint_states
  /sentry/odom
  /sentry/ground_truth/odom
  /v014_1_record/camera/image_preview_720x540
  /sentry/camera/camera_info
  /sentry/lidar/points
  /sentry/imu
  /sentry/fusion/colored_points
  /v014_1_record/fusion/lidar_projection/image_preview_720x540
  /sentry/fusion/lidar_projection/stats
  /tf
  /tf_static
)

v014_log "Starting 1 Hz image recorder throttle"
python3 "$ROOT/tools/v014_1_image_recorder_throttle.py" &
throttle_pid=$!
ros2 topic pub -r 20 /sentry/cmd_vel geometry_msgs/msg/Twist \
  '{linear: {x: 0.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}' \
  > "$ROOT/runtime/rosbag2_command_keepalive.log" 2>&1 &
command_pid=$!
trap 'kill -TERM "$throttle_pid" "$command_pid" 2>/dev/null || true' EXIT INT TERM
sleep 1
v014_log "Recording $DURATION s to $OUTPUT"
ros2 bag record \
  --output "$OUTPUT" \
  --storage mcap \
  --max-cache-size 0 \
  --max-bag-size 2147483648 \
  --disable-keyboard-controls \
  --storage-preset-profile fastwrite \
  --topics "${topics[@]}" &
recorder_pid=$!
printf '%s\n' "$recorder_pid" > "$ROOT/runtime/rosbag2_record.pid"
cleanup() {
  local rc=$?
  trap - EXIT INT TERM
  if kill -0 "$recorder_pid" 2>/dev/null; then
    kill -INT "$recorder_pid" 2>/dev/null || true
    for _ in $(seq 1 200); do
      kill -0 "$recorder_pid" 2>/dev/null || break
      sleep 0.1
    done
    if kill -0 "$recorder_pid" 2>/dev/null; then
      kill -TERM "$recorder_pid" 2>/dev/null || true
      sleep 2
      kill -KILL "$recorder_pid" 2>/dev/null || true
    fi
  fi
  kill -TERM "$throttle_pid" 2>/dev/null || true
  rm -f "$ROOT/runtime/rosbag2_record.pid"
  exit "$rc"
}
trap cleanup EXIT INT TERM
sleep "$DURATION"
kill -TERM "$recorder_pid" 2>/dev/null || true
wait "$recorder_pid" 2>/dev/null || true
kill -TERM "$command_pid" 2>/dev/null || true
wait "$command_pid" 2>/dev/null || true
kill -TERM "$throttle_pid" 2>/dev/null || true
wait "$throttle_pid" 2>/dev/null || true
ros2 bag info "$OUTPUT" | tee "$OUTPUT/INFO.txt"
[[ -s "$OUTPUT/metadata.yaml" ]] || {
  v014_error "Bag metadata is missing"
  exit 4
}
v014_log "Bag finalized: $OUTPUT"
