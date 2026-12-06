#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO="${SENTRY_GITHUB_REPO:-xkddyl/Team-TaiHe-Sentry}"
TAG="${SENTRY_RELEASE_TAG:-v015.3-handoff.2}"
cd "$ROOT"

gh release view "$TAG" --repo "$REPO" \
  --json tagName,isDraft,isPrerelease,url,targetCommitish,assets \
  > docs/history/root_handoff/GITHUB_RELEASE_RESPONSE.json
python3 tools/finalize_github_release.py
python3 - <<'PY'
import json
from pathlib import Path

status = json.loads(Path("docs/history/root_handoff/GITHUB_RELEASE_STATUS.json").read_text())
ok = (
    status.get("repository", {}).get("isPrivate") is True
    and status.get("is_prerelease") is True
    and status.get("all_assets_present_with_matching_size") is True
)
raise SystemExit(0 if ok else 1)
PY
