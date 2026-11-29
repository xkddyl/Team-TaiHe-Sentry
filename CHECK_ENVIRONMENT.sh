#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "$0")" && pwd)"
fail=0
pre_bootstrap=0
[[ "${1:-}" == "--pre-bootstrap" ]] && pre_bootstrap=1
if [[ -f "$ROOT/.env" ]]; then
  set -a
  # shellcheck disable=SC1091
  source "$ROOT/.env"
  set +a
fi
if [[ -f /opt/ros/jazzy/setup.bash ]]; then
  set +u
  # shellcheck disable=SC1091
  source /opt/ros/jazzy/setup.bash
  set -u
fi
for command in python3 ros2 colcon git gh git-lfs rsync zstd; do
  command -v "$command" >/dev/null || { echo "MISSING $command"; fail=1; }
done
if [[ -z "${ISAAC_SIM_ROOT:-}" ]]; then
  for candidate in \
    "$HOME/isaacsim" \
    "$HOME/IsaacSim" \
    "$HOME/isaac-sim" \
    "/opt/isaac-sim"
  do
    if [[ -x "$candidate/env/bin/isaacsim" ]] \
      || [[ -x "$candidate/isaac-sim.sh" ]]; then
      ISAAC_SIM_ROOT="$candidate"
      break
    fi
  done
fi
ISAAC_SIM_ROOT="${ISAAC_SIM_ROOT:-NOT_CONFIGURED}"
ISAAC_BIN="${ISAAC_BIN:-$ISAAC_SIM_ROOT/env/bin/isaacsim}"
if [[ -x "$ISAAC_BIN" ]]; then
  echo "PASS isaacsim: $ISAAC_BIN"
else
  echo "MISSING isaacsim: $ISAAC_BIN"
  echo "Set ISAAC_SIM_ROOT or ISAAC_BIN to a compatible installation."
  fail=1
fi
[[ -f /opt/ros/jazzy/setup.bash ]] \
  && echo "PASS ROS 2 Jazzy" || { echo "MISSING ROS 2 Jazzy"; fail=1; }
if [[ "$pre_bootstrap" == "0" ]]; then
  [[ -f "$ROOT/ros2_ws/install/setup.bash" ]] \
    && echo "PASS ROS workspace build" || { echo "MISSING ROS workspace build"; fail=1; }
fi
python3 -m json.tool "$ROOT/config/S_ROS_FUSION_01_V014_2.json" >/dev/null \
  && echo "PASS runtime configuration"
python3 - <<'PY' || fail=1
import importlib
modules=("numpy","scipy","yaml","cv2","matplotlib","psutil")
missing=[]
for name in modules:
    try:
        importlib.import_module(name)
    except Exception:
        missing.append(name)
print("PASS Python dependencies" if not missing else "MISSING Python dependencies: "+",".join(missing))
raise SystemExit(bool(missing))
PY
if [[ "$pre_bootstrap" == "0" ]]; then
  python3 "$ROOT/scripts/check_asset_root.py" || fail=1
  python3 "$ROOT/scripts/check_dependency_layers.py" \
    --output "$ROOT/runs/v016_overnight/DEPENDENCY_LAYER_CHECK.json" \
    || fail=1
fi
exit "$fail"
