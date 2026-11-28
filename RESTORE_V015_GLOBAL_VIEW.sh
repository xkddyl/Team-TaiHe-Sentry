#!/usr/bin/env bash
set -euo pipefail
ROOT="/home/xkddyl/RoboMaster/Sentinel/sentryusd/Sentry/Sentry/urdf/Sentry_fixed_2/mid360_specialist_20261106/generated/S-ROS-FUSION-01-V015-3"
cd "$ROOT"
python3 tools/gui_link.py run-file --file tools/restore_v015_global_view.py --allow-remote-exec --timeout 180

