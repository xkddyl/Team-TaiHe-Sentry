#!/usr/bin/env bash
set -euo pipefail

ROOT="/home/xkddyl/RoboMaster/Sentinel/sentryusd/Sentry/Sentry/urdf/Sentry_fixed_2/mid360_specialist_20261106/generated/S-ROS-FUSION-01-V015-3"
source "$ROOT/tools/v014_common.sh"
cd "$ROOT"
v014_prepare_runtime
v014_source_ros_env
v014_build_workspace_if_missing
v014_source_workspace
odom_x="$(jq -r '.odometry.world_to_odom_translation[0]' "$ROOT/config/S_ROS_FUSION_01_V014_2.json")"
odom_y="$(jq -r '.odometry.world_to_odom_translation[1]' "$ROOT/config/S_ROS_FUSION_01_V014_2.json")"
odom_z="$(jq -r '.odometry.world_to_odom_translation[2]' "$ROOT/config/S_ROS_FUSION_01_V014_2.json")"
odom_yaw="$(jq -r '.spawn.initial_yaw_rad' "$ROOT/config/S_ROS_FUSION_01_V014_2.json")"

node_present() {
  ros2 node list --no-daemon --spin-time 5 2>/dev/null | grep -qx "$1"
}

base_nodes_ready() {
  node_present /sentry_fusion \
    && node_present /sentry_sensor_sync_monitor \
    && node_present /sentry_tf_timestamp_bridge
}

all_nodes_ready() {
  base_nodes_ready && node_present /v014_motion_runtime
}

if v014_pid_alive "$V014_RUNTIME/ros2_launch.pid" && base_nodes_ready; then
  v014_log "V014 ROS 2 stack already RUNNING"
  exit 0
fi

if ros2 node list --no-daemon --spin-time 5 2>/dev/null \
  | grep -Eq '^/(sentry_fusion|sentry_sensor_sync_monitor|sentry_tf_timestamp_bridge|v014_motion_runtime)$'; then
  v014_error "V014 ROS nodes already exist without the owned launcher PID"
  v014_error "Run ./STOP_V014_ALL.sh before starting again"
  exit 2
fi

stamp="$(date +%Y%m%d_%H%M%S)_$$"
run_dir="$V014_RUNS/ros2_$stamp"
mkdir -p "$run_dir"
ln -sfn "$run_dir" "$V014_RUNTIME/ros2_latest"

setsid bash -c \
  "cd '$ROOT' && exec ros2 launch sentry_fusion v013_fusion.launch.py" \
  >"$run_dir/fusion_launch.log" 2>&1 &
fusion_pid=$!
printf '%s\n' "$fusion_pid" >"$V014_RUNTIME/fusion_launch.pid"

setsid bash -c \
  "cd '$ROOT' && exec ros2 run tf2_ros static_transform_publisher --x '$odom_x' --y '$odom_y' --z '$odom_z' --roll 0 --pitch 0 --yaw '$odom_yaw' --frame-id world --child-frame-id odom --ros-args -p use_sim_time:=true" \
  >"$run_dir/static_tf.log" 2>&1 &
static_pid=$!
printf '%s\n' "$static_pid" >"$V014_RUNTIME/static_tf.pid"

setsid python3 tools/v014_watch.py \
  >"$run_dir/motion_watch.log" 2>&1 &
watch_pid=$!
printf '%s\n' "$watch_pid" >"$V014_RUNTIME/motion_watch.pid"
printf '%s\n' "$fusion_pid" >"$V014_RUNTIME/ros2_launch.pid"

cleanup() {
  local rc=$?
  trap - EXIT INT TERM
  python3 tools/v014_runtime.py stop-ros \
    >"$V014_RUNTIME/ros2_stop_on_exit.json" 2>&1 || true
  for pid in "$watch_pid" "$static_pid" "$fusion_pid"; do
    kill -TERM "$pid" 2>/dev/null || true
  done
  sleep 1
  for pid in "$watch_pid" "$static_pid" "$fusion_pid"; do
    kill -KILL "$pid" 2>/dev/null || true
    wait "$pid" 2>/dev/null || true
  done
  rm -f "$V014_RUNTIME"/ros2_launch.pid \
    "$V014_RUNTIME"/fusion_launch.pid \
    "$V014_RUNTIME"/static_tf.pid \
    "$V014_RUNTIME"/motion_watch.pid
  [[ "$rc" == "0" ]] && exit 0
  exit 130
}
trap cleanup EXIT INT TERM

for _ in $(seq 1 40); do
  if base_nodes_ready; then
    break
  fi
  for pid in "$fusion_pid" "$static_pid" "$watch_pid"; do
    kill -0 "$pid" 2>/dev/null || {
      v014_error "V014 child process $pid exited during startup"
      tail -100 "$run_dir/fusion_launch.log" >&2 || true
      tail -100 "$run_dir/static_tf.log" >&2 || true
      tail -100 "$run_dir/motion_watch.log" >&2 || true
      exit 1
    }
  done
  sleep 1
done
base_nodes_ready || {
  v014_error "V014 base ROS 2 nodes did not become ready within 40 seconds"
  tail -120 "$run_dir/fusion_launch.log" >&2 || true
  tail -120 "$run_dir/motion_watch.log" >&2 || true
  exit 1
}

v014_log "V014 base ROS 2 stack READY"
v014_log "  fusion_node / sync_monitor / tf_timestamp_bridge"
v014_log "  static world -> odom"
v014_log "  Play-epoch watcher"
v014_log "Logs: $run_dir"
v014_log "Press Ctrl+C to stop the V014 ROS 2 stack."

set +e
wait "$watch_pid"
rc=$?
set -e
exit "$rc"
