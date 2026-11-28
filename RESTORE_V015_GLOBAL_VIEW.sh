#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$ROOT"
python3 tools/gui_link.py run-file --file tools/restore_v015_global_view.py --allow-remote-exec --timeout 180

