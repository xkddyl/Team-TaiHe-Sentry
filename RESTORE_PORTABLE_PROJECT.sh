#!/usr/bin/env bash
set -euo pipefail
BACKUPS="/home/xkddyl/RoboMaster/Engineering_Backups"
TARGET="${1:?usage: RESTORE_PORTABLE_PROJECT.sh TARGET_DIRECTORY}"
ASSETS="${2:-$TARGET/assets/backup/SENTRY_ASSETS_BACKUP}"
if [[ -e "$TARGET" && "${3:-}" != "--allow-existing" ]]; then
  echo "Target exists; refusing to overwrite: $TARGET" >&2
  echo "Use a new path or pass --allow-existing explicitly." >&2
  exit 2
fi
mkdir -p "$TARGET" "$ASSETS"
tar --zstd -xf "$BACKUPS/SENTRY_V015_3_PORTABLE.tar.zst" -C "$TARGET" --strip-components=1
tar --zstd -xf "$BACKUPS/SENTRY_ASSETS_BACKUP.tar.zst" -C "$ASSETS" --strip-components=1
"$TARGET/RELOCATE_PROJECT.sh" "$TARGET" "$ASSETS"
echo "Restored V015.3 portable project to $TARGET"
