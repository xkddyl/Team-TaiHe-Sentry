#!/usr/bin/env bash
set -euo pipefail
ROOT="/home/xkddyl/RoboMaster/Sentinel/sentryusd/Sentry/Sentry/urdf/Sentry_fixed_2/mid360_specialist_20261106/generated/S-ROS-FUSION-01-V015-3"
RECORDER="/home/xkddyl/RoboMaster/Sentinel/sentryusd/Sentry/Sentry/urdf/Sentry_fixed_2/mid360_specialist_20261106/generated/S-ROS-FUSION-01-V014-2/tools/record_desktop_scrot_mp4.sh"
mkdir -p "$ROOT/videos"
xdg-screensaver reset
xset dpms force on 2>/dev/null || true
xdotool mousemove 30 30 click 1 2>/dev/null || true

case "${1:-all}" in
  realtime)
    "$RECORDER" "$ROOT/videos/V015_REALTIME_SLAM.mp4" 90 2
    ;;
  loop)
    "$RECORDER" "$ROOT/videos/V015_LOOP_CLOSURE.mp4" 140 2 &
    recorder=$!
    "$ROOT/RUN_V015_LOOP_CLOSURE_TEST.sh"
    wait "$recorder"
    ;;
  relocalization)
    "$RECORDER" "$ROOT/videos/V015_MAP_SAVE_RELOCALIZATION.mp4" 30 2 &
    recorder=$!
    "$ROOT/SAVE_V015_MAP.sh"
    "$ROOT/RUN_V015_RELOCALIZATION_TEST.sh"
    wait "$recorder"
    ;;
  full)
    xset s off -dpms 2>/dev/null || true
    (
      while true; do
        xset dpms force on 2>/dev/null || true
        xdotool mousemove_relative -- 1 0 2>/dev/null || true
        sleep 8
      done
    ) &
    wake_pid=$!
    "$RECORDER" "$ROOT/videos/V015_FULL_SYSTEM_ACCEPTANCE.mp4" 90 2 &
    recorder=$!
    python3 "$ROOT/tools/probe_v015_gimbal_coverage.py" \
      --quick --output COVERAGE_VIDEO.json
    wait "$recorder"
    kill "$wake_pid" 2>/dev/null || true
    wait "$wake_pid" 2>/dev/null || true
    xset s on +dpms 2>/dev/null || true
    ;;
  all)
    "$0" realtime
    "$0" loop
    "$0" relocalization
    "$0" full
    ;;
  --help|-h)
    echo "Usage: $0 [realtime|loop|relocalization|full|all]"
    ;;
  *)
    echo "Unknown video set: $1" >&2
    exit 2
    ;;
esac

