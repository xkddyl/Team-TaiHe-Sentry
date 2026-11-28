#!/usr/bin/env python3
"""Authenticated localhost client for the dedicated V014 Isaac Sim GUI."""

from __future__ import annotations

import argparse
import json
import re
import socket
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
LATEST_PATHS = (ROOT / "gui_runs/LATEST", ROOT / "headless_runs/LATEST")
TOKEN_RE = re.compile(r"Python server authentication token:\s*([^\s]+)")


def load_token():
    candidates = [path for path in LATEST_PATHS if path.is_file()]
    if not candidates:
        raise RuntimeError("V015.2 GUI/headless session pointer is missing")
    latest = max(candidates, key=lambda path: path.stat().st_mtime)
    run = Path(latest.read_text(encoding="utf-8").strip()).resolve()
    if run.parent not in {
        (ROOT / "gui_runs").resolve(),
        (ROOT / "headless_runs").resolve(),
    }:
        raise RuntimeError("Session pointer is outside the V015.2 project")
    log = run / "kit_console.log"
    match = TOKEN_RE.search(
        log.read_text(encoding="utf-8", errors="replace")
    )
    if not match:
        raise RuntimeError("Isaac Sim Python server token is not ready")
    return match.group(1), run


def remote(payload, token, timeout=60):
    request = {
        **payload,
        "auth_token": token,
        "context": "sentry_s_ros_fusion_v014_gui",
    }
    with socket.create_connection(("127.0.0.1", 8226), timeout=5) as stream:
        stream.settimeout(timeout)
        stream.sendall(json.dumps(request).encode("utf-8"))
        stream.shutdown(socket.SHUT_WR)
        output = bytearray()
        while True:
            block = stream.recv(65536)
            if not block:
                break
            output.extend(block)
            if len(output) > 30 * 1024 * 1024:
                raise RuntimeError("unexpectedly large GUI response")
    result = json.loads(output.decode("utf-8"))
    if result.get("status") != "ok":
        raise RuntimeError(
            "Isaac remote error: "
            + json.dumps(result, ensure_ascii=False)[:4000]
        )
    return result


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("command", choices=("status", "run-file"))
    parser.add_argument("--file", type=Path)
    parser.add_argument("--allow-remote-exec", action="store_true")
    parser.add_argument("--timeout", type=float, default=600.0)
    args = parser.parse_args()
    token, run = load_token()
    if args.command == "status":
        result = remote(
            {
                "code": (
                    "import omni.usd, omni.timeline; "
                    "print('GUI CONNECTED'); "
                    "print('TIMELINE:', "
                    "omni.timeline.get_timeline_interface().is_playing()); "
                    "print('STAGE:', omni.usd.get_context().get_stage_url())"
                )
            },
            token,
        )
    else:
        if not args.allow_remote_exec or not args.file:
            raise RuntimeError("run-file requires --file and --allow-remote-exec")
        file_path = args.file.expanduser().resolve()
        if not file_path.is_relative_to(ROOT):
            raise RuntimeError("remote script must be inside the V014 project")
        if file_path.suffix != ".py" or not file_path.is_file():
            raise RuntimeError("remote script must be an existing Python file")
        source = file_path.read_text(encoding="utf-8")
        # The Python server normally evaluates each request in a shared module
        # namespace. Isolate long-running runtime scripts from one-off probes,
        # which otherwise overwrite constants such as OUTPUT.
        code = f"""
import ast as _v014_ast
import inspect as _v014_inspect
_v014_scope = {{
    "__name__": "__main__",
    "__file__": {str(file_path)!r},
}}
_v014_compiled = compile(
    {source!r},
    {str(file_path)!r},
    "exec",
    flags=_v014_ast.PyCF_ALLOW_TOP_LEVEL_AWAIT,
    dont_inherit=True,
)
_v014_result = eval(_v014_compiled, _v014_scope)
if _v014_inspect.isawaitable(_v014_result):
    await _v014_result
"""
        result = remote(
            {
                "code": code,
                "timeout": args.timeout,
            },
            token,
            timeout=args.timeout + 10.0,
        )
    print("session:", run)
    print(json.dumps(result, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
