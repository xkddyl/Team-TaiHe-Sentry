#!/usr/bin/env python3
"""Fail closed until required human reviews have signed evidence."""

from __future__ import annotations

import argparse
import json
from datetime import datetime, timezone
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
DEFAULT_DOCUMENT = ROOT / "docs/audit/HUMAN_REVIEW_REQUIRED.md"
DEFAULT_OUTPUT = ROOT / "runs/v016_overnight/HUMAN_REVIEW_GATE.json"


def evaluate(document):
    lines = Path(document).read_text(encoding="utf-8").splitlines()
    pending = [line.strip() for line in lines if "PENDING_HUMAN_REVIEW" in line]
    unsigned = []
    in_table = False
    for line in lines:
        if line.startswith("| 项目 |"):
            in_table = True
            continue
        if in_table and not line.startswith("|"):
            break
        if not in_table or line.startswith("| ---"):
            continue
        cells = [cell.strip() for cell in line.strip().strip("|").split("|")]
        if len(cells) >= 4 and cells[0] not in {"项目", ""}:
            if not cells[1] or not cells[2] or not cells[3]:
                unsigned.append(cells[0])
    required = sorted(set(unsigned) | {
        line.split("`")[1]
        for line in pending
        if line.count("`") >= 2
    })
    return {
        "document": str(Path(document).resolve()),
        "pending_markers": len(pending),
        "unsigned_rows": unsigned,
        "required_reviews": required,
        "approved": not pending and not unsigned,
    }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--document", type=Path, default=DEFAULT_DOCUMENT)
    parser.add_argument("--output", type=Path, default=DEFAULT_OUTPUT)
    parser.add_argument(
        "--development",
        action="store_true",
        help="Allow development checkpoints but never mark release ready.",
    )
    args = parser.parse_args()
    result = evaluate(args.document)
    result.update(
        {
            "schema": "TAIHE-SENTRY-V016-HUMAN-REVIEW-GATE-001",
            "generated_at": datetime.now(timezone.utc).isoformat(),
            "release_gate": "PASS" if result["approved"] else "BLOCKED",
            "result": (
                "PASS"
                if result["approved"]
                else "DEVELOPMENT_ONLY_HUMAN_REVIEW_PENDING"
                if args.development
                else "BLOCKED_HUMAN_REVIEW_PENDING"
            ),
        }
    )
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(
        json.dumps(result, indent=2) + "\n", encoding="utf-8"
    )
    print(json.dumps(result, indent=2))
    success = result["approved"] or args.development
    raise SystemExit(0 if success else 1)


if __name__ == "__main__":
    main()
