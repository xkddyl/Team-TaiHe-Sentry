#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$ROOT"
MESSAGE="${1:?usage: SYNC_PROJECT.sh COMMIT_MESSAGE}"
git status --short --branch
git add -A
if git diff --cached --quiet; then
  echo "No staged changes."
  exit 0
fi
git commit -m "$MESSAGE"
git push origin HEAD
REMOTE_SHA="$(git rev-parse origin/$(git rev-parse --abbrev-ref HEAD))"
LOCAL_SHA="$(git rev-parse HEAD)"
python3 - "$ROOT" "$LOCAL_SHA" "$REMOTE_SHA" <<'PY'
import json,sys
from datetime import datetime, timezone
from pathlib import Path
root=Path(sys.argv[1]); local=sys.argv[2]; remote=sys.argv[3]
(root/'docs/history/root_handoff/CHECKPOINT_SYNC_STATUS.json').write_text(json.dumps({
  "schema":"TAIHE-SENTRY-CHECKPOINT-SYNC-STATUS-001",
  "updated_at":datetime.now(timezone.utc).isoformat(),
  "local_commit":local,
  "remote_commit":remote,
  "state":"SYNCED" if local==remote else "UNSYNCED",
},indent=2)+"\n")
PY
echo "Local=$LOCAL_SHA remote=$REMOTE_SHA"
