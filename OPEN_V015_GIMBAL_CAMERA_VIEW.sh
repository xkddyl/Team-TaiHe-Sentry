#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$ROOT"
python3 tools/gui_link.py run-file --file tools/open_v015_camera_view.py --allow-remote-exec --timeout 180

