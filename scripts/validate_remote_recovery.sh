#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
RECOVERY_ROOT="${1:-}"
REPO="${SENTRY_GITHUB_REPO:-xkddyl/Team-TaiHe-Sentry}"
TAG="${SENTRY_RELEASE_TAG:-v015.3-handoff.2}"
GIT_REF="${SENTRY_GIT_REF:-main}"
ISAAC_SIM_ROOT="${ISAAC_SIM_ROOT:-}"

if [[ -z "$RECOVERY_ROOT" || -z "$ISAAC_SIM_ROOT" ]]; then
  echo "Usage: ISAAC_SIM_ROOT=/path/to/isaac ./scripts/validate_remote_recovery.sh NEW_EMPTY_DIRECTORY" >&2
  exit 2
fi
if [[ -e "$RECOVERY_ROOT" \
  && -n "$(find "$RECOVERY_ROOT" -mindepth 1 -maxdepth 1 -print -quit)" ]]; then
  echo "Refusing to use non-empty recovery directory: $RECOVERY_ROOT" >&2
  exit 3
fi
mkdir -p "$RECOVERY_ROOT"
RECOVERY_ROOT="$(realpath "$RECOVERY_ROOT")"
PROJECT="$RECOVERY_ROOT/Team-TaiHe-Sentry"
ASSET_ROOT="$RECOVERY_ROOT/assets"

clone_with_retry() {
  local attempt
  for attempt in 1 2 3 4 5; do
    rm -rf "$PROJECT.partial"
    if git clone --branch "$GIT_REF" \
      "https://github.com/$REPO.git" "$PROJECT.partial"; then
      mv "$PROJECT.partial" "$PROJECT"
      return 0
    fi
    sleep $((attempt * 3))
  done
  return 1
}

stop_owned_project() {
  if [[ -x "$PROJECT/STOP_V015_3_ALL.sh" ]]; then
    (cd "$PROJECT" && ./STOP_V015_3_ALL.sh) || true
  fi
}
trap stop_owned_project EXIT

clone_with_retry
cd "$PROJECT"
if [[ "$GIT_REF" == v* ]] \
  && ! git tag --points-at HEAD | grep -Fxq "$GIT_REF"; then
  echo "Recovered HEAD is not tagged $TAG" >&2
  exit 4
fi

export SENTRY_ASSET_ROOT="$ASSET_ROOT"
export ISAAC_SIM_ROOT
export SENTRY_RELEASE_TAG="$TAG"

for attempt in 1 2 3; do
  if ./BOOTSTRAP.sh --download-assets --skip-build \
    2>&1 | tee "$RECOVERY_ROOT/bootstrap_assets_retry.log"; then
    break
  fi
  [[ "$attempt" -lt 3 ]] || exit 5
  sleep $((attempt * 5))
done

./CHECK_ENVIRONMENT.sh --pre-bootstrap \
  | tee "$RECOVERY_ROOT/check_environment_prebuild.log"
./CHECK_PROJECT_STATE.sh | tee "$RECOVERY_ROOT/check_project_state.log"
python3 scripts/audit_portable_paths.py \
  | tee "$RECOVERY_ROOT/path_relocation_audit.log"
python3 scripts/check_asset_root.py \
  | tee "$RECOVERY_ROOT/asset_root_check.log"

set +u
# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash
set -u
cd "$PROJECT/ros2_ws"
colcon build --symlink-install \
  2>&1 | tee "$RECOVERY_ROOT/rebuild_after_root_fix.log"
cp "$RECOVERY_ROOT/rebuild_after_root_fix.log" "$RECOVERY_ROOT/build.log"
cd "$PROJECT"
./CHECK_ENVIRONMENT.sh | tee "$RECOVERY_ROOT/check_environment_postbuild.log"

mkdir -p "$RECOVERY_ROOT/formal_map_snapshot"
rsync -a \
  "$PROJECT/maps/rmul2027_3v3_v015_3/" \
  "$RECOVERY_ROOT/formal_map_snapshot/"
timeout 480 ./START_V015_3_HEADLESS_MAPPING.sh \
  | tee "$RECOVERY_ROOT/mapping_start.log"
./CHECK_V015_3_STATUS.sh --json > "$RECOVERY_ROOT/mapping_status.json"
set +u
# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash
# shellcheck disable=SC1091
source ros2_ws/install/setup.bash
set -u
export ROS_DOMAIN_ID=57
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
ros2 service call /sentry/slam/load_map \
  std_srvs/srv/Trigger '{}' | tee "$RECOVERY_ROOT/map_load.log"
./STOP_V015_3_ALL.sh | tee "$RECOVERY_ROOT/mapping_stop.log"
./CHECK_V015_3_STATUS.sh --json \
  > "$RECOVERY_ROOT/mapping_stopped_status.json"
rsync -a --delete \
  "$RECOVERY_ROOT/formal_map_snapshot/" \
  "$PROJECT/maps/rmul2027_3v3_v015_3/"
sha256sum \
  "$PROJECT/maps/rmul2027_3v3_v015_3/keyframes/keyframes.json" \
  "$PROJECT/maps/rmul2027_3v3_v015_3/pose_graph.json" \
  > "$RECOVERY_ROOT/formal_map_restored_sha256.txt"

timeout 480 ./START_V015_3_HEADLESS_FUSION.sh \
  | tee "$RECOVERY_ROOT/headless_fusion_start.log"
python3 tools/gui_link.py run-file \
  --file tools/audit_recovered_stage.py \
  --allow-remote-exec \
  --timeout 120 \
  | tee "$RECOVERY_ROOT/restored_stage_audit.log"
python3 tools/hold_v015_display.py \
  > "$RECOVERY_ROOT/gimbal_hold.log" 2>&1 &
GIMBAL_PID=$!
sleep 8
timeout 150 python3 tools/capture_fusion_snapshot.py \
  --timeout 120 \
  --output "$RECOVERY_ROOT/fusion_snapshot_yaw" \
  > "$RECOVERY_ROOT/fusion_snapshot_yaw.json"
kill -TERM "$GIMBAL_PID" 2>/dev/null || true
wait "$GIMBAL_PID" 2>/dev/null || true
cp "$RECOVERY_ROOT/headless_fusion_start.log" \
  "$RECOVERY_ROOT/headless_fusion_retry.log"

./STOP_V015_3_ALL.sh | tee "$RECOVERY_ROOT/final_stop.log"
./CHECK_V015_3_STATUS.sh --json \
  > "$RECOVERY_ROOT/final_stopped_status.json"

SENTRY_RELEASE_TAG="$TAG" \
SENTRY_GIT_REF="$GIT_REF" \
SENTRY_ASSET_ROOT="$ASSET_ROOT" \
python3 tools/finalize_remote_recovery.py \
  --recovery-root "$RECOVERY_ROOT" \
  | tee "$RECOVERY_ROOT/finalize.log"

python3 - "$PROJECT/runs/remote_recovery/RESULT.json" <<'PY'
import json
import sys
from pathlib import Path

result = json.loads(Path(sys.argv[1]).read_text(encoding="utf-8"))
print(json.dumps({
    "status": result["status"],
    "recovery_root": result["recovery_root"],
    "tested_remote_commit": result["remote_commit"],
    "cross_device_recovery": result["cross_device_recovery"],
}, indent=2))
raise SystemExit(
    0 if result["status"] == "REMOTE_CLEAN_RECOVERY_PASS" else 1
)
PY
