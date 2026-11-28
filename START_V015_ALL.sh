#!/usr/bin/env bash
set -euo pipefail

ROOT="/home/xkddyl/RoboMaster/Sentinel/sentryusd/Sentry/Sentry/urdf/Sentry_fixed_2/mid360_specialist_20261106/generated/S-ROS-FUSION-01-V015-3"
source "$ROOT/tools/v014_common.sh"
cd "$ROOT"
v014_prepare_runtime

play_after_start=1
start_rviz=1
for arg in "$@"; do
  case "$arg" in
    --play) play_after_start=1 ;;
    --no-play) play_after_start=0 ;;
    --no-rviz) start_rviz=0 ;;
    *) printf '[V015][ERROR] Unknown option: %s\n' "$arg" >&2; exit 2 ;;
  esac
done

./01_START_V014_ISAAC.sh
v014_build_workspace_if_missing
v014_source_ros_env
v014_source_workspace

nodes="$(ros2 node list --no-daemon --spin-time 5 2>/dev/null || true)"
if ! grep -qx '/sentry_slam' <<<"$nodes"; then
  stamp="$(date +%Y%m%d_%H%M%S)_$$"
  run_dir="$V014_RUNS/ros2_$stamp"
  mkdir -p "$run_dir"
  ln -sfn "$run_dir" "$V014_RUNTIME/ros2_latest"
  setsid bash -lc "cd '$ROOT' && source '$V014_ROS_SETUP' && source '$V014_WS_SETUP' && exec ros2 launch sentry_fusion v013_fusion.launch.py" >"$run_dir/fusion_slam.log" 2>&1 &
  printf '%s\n' "$!" >"$V014_RUNTIME/ros2_launch.pid"
fi

nodes="$(ros2 node list --no-daemon --spin-time 5 2>/dev/null || true)"
if ! grep -qx '/v014_play_epoch_watcher' <<<"$nodes"; then
  setsid python3 tools/v014_watch.py >"$V014_RUNTIME/v015_watch.log" 2>&1 &
  printf '%s\n' "$!" >"$V014_RUNTIME/motion_watch.pid"
fi

for _ in $(seq 1 60); do
  nodes="$(ros2 node list --no-daemon --spin-time 3 2>/dev/null || true)"
  grep -qx '/sentry_fusion' <<<"$nodes" \
    && grep -qx '/sentry_slam_preprocess' <<<"$nodes" \
    && grep -qx '/sentry_slam' <<<"$nodes" \
    && break
  sleep 1
done
for node in /sentry_fusion /sentry_slam_preprocess /sentry_slam; do
  grep -qx "$node" <<<"$nodes" || {
    tail -160 "$V014_RUNTIME/ros2_latest/fusion_slam.log" >&2 || true
    exit 1
  }
done

if ! pgrep -f "python3 tools/hold_v015_display.py" >/dev/null 2>&1; then
  setsid python3 tools/hold_v015_display.py \
    >"$V014_RUNTIME/display_hold.log" 2>&1 &
  printf '%s\n' "$!" >"$V014_RUNTIME/display_hold.pid"
fi

if [[ "$start_rviz" == "1" && -f "$ROOT/OPEN_V015_SLAM_VIEW.sh" ]]; then
  setsid "$ROOT/OPEN_V015_SLAM_VIEW.sh" >"$V014_RUNTIME/rviz_v015.log" 2>&1 &
  printf '%s\n' "$!" >"$V014_RUNTIME/rviz.pid"
fi

if [[ "$play_after_start" == "1" ]]; then
  python3 tools/gui_link.py run-file --file tools/play_v014_timeline.py --allow-remote-exec --timeout 120 || true
  sleep 8
fi

./CHECK_V015_STATUS.sh
printf '[V015] started; runtime=%s\n' "$V014_RUNTIME"

