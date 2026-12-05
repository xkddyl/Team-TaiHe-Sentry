#!/usr/bin/env python3
"""Atomically promote a fully verified external asset root."""

from __future__ import annotations

import argparse
import ctypes
import errno
import json
import os
import shutil
import time
from datetime import datetime, timezone
from pathlib import Path


def exchange_directories(left, right):
    libc = ctypes.CDLL(None, use_errno=True)
    renameat2 = getattr(libc, "renameat2", None)
    if renameat2 is None:
        raise OSError(
            errno.ENOTSUP,
            "renameat2 is unavailable; refusing non-atomic asset promotion",
        )
    renameat2.argtypes = [
        ctypes.c_int,
        ctypes.c_char_p,
        ctypes.c_int,
        ctypes.c_char_p,
        ctypes.c_uint,
    ]
    renameat2.restype = ctypes.c_int
    result = renameat2(
        -100,
        os.fsencode(left),
        -100,
        os.fsencode(right),
        2,
    )
    if result != 0:
        error = ctypes.get_errno()
        raise OSError(error, os.strerror(error), str(left), str(right))


def promote(staging, target, exchange=exchange_directories):
    staging = Path(staging).resolve()
    target = Path(target).resolve()
    if staging == target:
        raise ValueError("staging and target must be distinct asset roots")
    if not staging.is_dir():
        raise ValueError("staging asset root does not exist")
    if staging.parent != target.parent:
        raise ValueError("staging and target must share a parent filesystem")
    backup = None
    exchanged = False
    try:
        if target.exists():
            if not target.is_dir():
                raise ValueError("target asset root exists but is not a directory")
            exchange(staging, target)
            exchanged = True
            backup = target.parent / (
                f".{target.name}.previous-{time.time_ns()}"
            )
            os.replace(staging, backup)
            state = "PROMOTED_WITH_BACKUP"
        else:
            os.replace(staging, target)
            state = "PROMOTED_NEW"
    except Exception:
        # A failed exchange leaves both directories in their original places.
        # Roll back only a completed exchange whose backup rename then failed.
        if exchanged:
            exchange(staging, target)
        raise
    return {
        "schema": "TAIHE-SENTRY-V016-ASSET-PROMOTION-001",
        "generated_at": datetime.now(timezone.utc).isoformat(),
        "status": state,
        "staging": str(staging),
        "target": str(target),
        "backup": str(backup) if backup else None,
    }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--staging", type=Path, required=True)
    parser.add_argument("--target", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    result = promote(args.staging, args.target)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(
        json.dumps(result, indent=2) + "\n",
        encoding="utf-8",
    )
    print(json.dumps(result))


if __name__ == "__main__":
    main()
