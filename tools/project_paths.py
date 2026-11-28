"""Portable project and external-asset path resolution."""

from __future__ import annotations

import os
from pathlib import Path


PROJECT_ROOT = Path(
    os.environ.get("SENTRY_PROJECT_ROOT", Path(__file__).resolve().parents[1])
).resolve()


def resolve_path(value: str | Path) -> Path:
    expanded = Path(os.path.expandvars(str(value)))
    if expanded.is_absolute():
        return expanded.resolve()
    return (PROJECT_ROOT / expanded).resolve()
