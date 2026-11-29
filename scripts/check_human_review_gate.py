#!/usr/bin/env python3
"""Fail closed until every required human review is demonstrably valid."""

from __future__ import annotations

import argparse
import hashlib
import json
import os
import re
import subprocess
from datetime import datetime, timezone
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
DEFAULT_DOCUMENT = ROOT / "docs/audit/HUMAN_REVIEW_REQUIRED.md"
DEFAULT_AUTHORITY = ROOT / "config/human_review_authority.json"
DEFAULT_OUTPUT = (
    ROOT
    / "runs/human_review_gate"
    / (
        datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
        + f"-{os.getpid()}.json"
    )
)
REQUIRED_REVIEWS = (
    "COORDINATE_CONTRACT",
    "SLAM_TIME_MODEL",
    "TF_GROUND_TRUTH",
    "ICP_DEGENERACY",
    "OCCUPANCY_MODEL",
    "CONTROL_SAFETY",
    "MAP_TRANSACTION",
    "RESEARCH_DESIGN",
)
COMMIT_PATTERN = re.compile(r"^[0-9a-f]{40}$")
HASH_PATTERN = re.compile(r"^[0-9a-f]{64}$")


def sha256(path):
    digest = hashlib.sha256()
    with Path(path).open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def parse_status(lines):
    for line in lines:
        match = re.fullmatch(r"\s*审核状态：`([^`]+)`\s*", line)
        if match:
            return match.group(1)
    return None


def parse_required_ids(lines):
    for line in lines:
        match = re.fullmatch(r"\s*<!--\s*required-reviews:\s*(.*?)\s*-->\s*", line)
        if match:
            return tuple(
                item.strip() for item in match.group(1).split(",") if item.strip()
            )
    return ()


def parse_rows(lines):
    rows = []
    in_table = False
    for line in lines:
        if line.startswith("| 审核ID |"):
            in_table = True
            continue
        if in_table and not line.startswith("|"):
            break
        if not in_table or line.startswith("| ---"):
            continue
        cells = [cell.strip() for cell in line.strip().strip("|").split("|")]
        if len(cells) != 8:
            rows.append(
                {
                    "_malformed": True,
                    "cells": cells,
                }
            )
            continue
        rows.append(
            {
                "_malformed": False,
                "id": cells[0],
                "title": cells[1],
                "reviewer": cells[2],
                "reviewed_at": cells[3],
                "conclusion": cells[4],
                "reviewed_commit": cells[5].lower(),
                "evidence": cells[6],
                "evidence_hash": cells[7].lower(),
            }
        )
    return rows


def load_authority(path):
    try:
        payload = json.loads(Path(path).read_text(encoding="utf-8"))
    except (OSError, ValueError, TypeError) as exc:
        return {}, [f"invalid reviewer authority: {exc}"]
    if payload.get("schema") != "TAIHE-SENTRY-HUMAN-REVIEW-AUTHORITY-001":
        return {}, ["unsupported reviewer authority schema"]
    reviewers = payload.get("reviewers")
    if not isinstance(reviewers, list):
        return {}, ["reviewer authority must contain a list"]
    result = {}
    reasons = []
    for row in reviewers:
        if not isinstance(row, dict):
            reasons.append("invalid reviewer authority row")
            continue
        reviewer_id = row.get("id")
        if not isinstance(reviewer_id, str) or not reviewer_id:
            reasons.append("reviewer authority row lacks an id")
            continue
        if reviewer_id in result:
            reasons.append(f"duplicate reviewer authority: {reviewer_id}")
        result[reviewer_id] = row
    return result, reasons


def evaluate(
    document,
    authority_path,
    reviewed_commit,
    evidence_root,
    maximum_age_days=30,
    now=None,
):
    reasons = []
    try:
        lines = Path(document).read_text(encoding="utf-8").splitlines()
    except OSError as exc:
        lines = []
        reasons.append(f"review document unreadable: {exc}")
    if not lines:
        reasons.append("review document is empty")

    status = parse_status(lines)
    if status != "APPROVED":
        reasons.append(f"review status is not APPROVED: {status or 'MISSING'}")
    declared_required = parse_required_ids(lines)
    if declared_required != REQUIRED_REVIEWS:
        reasons.append("required review declaration is missing or inconsistent")

    authorities, authority_reasons = load_authority(authority_path)
    reasons.extend(authority_reasons)
    rows = parse_rows(lines)
    if any(row.get("_malformed") for row in rows):
        reasons.append("review table contains a malformed row")
    reviews = {}
    for row in rows:
        if row.get("_malformed"):
            continue
        review_id = row["id"]
        if not review_id:
            reasons.append("review row lacks an id")
            continue
        reviews.setdefault(review_id, []).append(row)
        if review_id not in REQUIRED_REVIEWS:
            reasons.append(f"unexpected review id: {review_id}")
    for review_id in REQUIRED_REVIEWS:
        if review_id not in reviews:
            reasons.append(f"missing review: {review_id}")
        elif len(reviews[review_id]) != 1:
            reasons.append(f"duplicate review rows: {review_id}")

    if not isinstance(reviewed_commit, str) or not COMMIT_PATTERN.fullmatch(
        reviewed_commit.lower()
    ):
        reasons.append("expected reviewed commit is not a full 40-hex SHA")
        reviewed_commit = ""
    now = now or datetime.now(timezone.utc)
    if now.tzinfo is None:
        now = now.replace(tzinfo=timezone.utc)
    evidence_root = Path(evidence_root).resolve()
    for review_id, entries in reviews.items():
        if len(entries) != 1 or review_id not in REQUIRED_REVIEWS:
            continue
        row = entries[0]
        reviewer = authorities.get(row["reviewer"])
        if reviewer is None or reviewer.get("authorized") is not True:
            reasons.append(
                f"{review_id} reviewer is not authorized: {row['reviewer'] or 'MISSING'}"
            )
        if row["conclusion"] != "APPROVED":
            reasons.append(
                f"{review_id} conclusion is not APPROVED: "
                f"{row['conclusion'] or 'MISSING'}"
            )
        if row["reviewed_commit"] != reviewed_commit.lower():
            reasons.append(
                f"{review_id} reviewed commit mismatch: "
                f"{row['reviewed_commit'] or 'MISSING'}"
            )
        try:
            reviewed_at = datetime.fromisoformat(
                row["reviewed_at"].replace("Z", "+00:00")
            )
            if reviewed_at.tzinfo is None:
                raise ValueError("timezone required")
            reviewed_at = reviewed_at.astimezone(timezone.utc)
            age_days = (now - reviewed_at).total_seconds() / 86400.0
            if age_days < -5.0 / 1440.0:
                reasons.append(f"{review_id} review timestamp is in the future")
            elif age_days > float(maximum_age_days):
                reasons.append(
                    f"{review_id} review expired: age={age_days:.1f} days"
                )
        except ValueError:
            reasons.append(f"{review_id} review timestamp is invalid")
        evidence = Path(row["evidence"])
        if not row["evidence"] or evidence.is_absolute():
            reasons.append(f"{review_id} evidence path is missing or absolute")
        elif ".." in evidence.parts:
            reasons.append(f"{review_id} evidence path escapes project root")
        elif not HASH_PATTERN.fullmatch(row["evidence_hash"]):
            reasons.append(f"{review_id} evidence hash is invalid")
        else:
            evidence_path = (evidence_root / evidence).resolve()
            try:
                evidence_path.relative_to(evidence_root)
            except ValueError:
                reasons.append(f"{review_id} evidence path escapes project root")
            else:
                if not evidence_path.is_file():
                    reasons.append(f"{review_id} evidence is missing")
                elif sha256(evidence_path) != row["evidence_hash"]:
                    reasons.append(f"{review_id} evidence hash mismatch")

    reasons = sorted(set(reasons))
    return {
        "document": str(Path(document).resolve()),
        "authority": str(Path(authority_path).resolve()),
        "reviewed_commit": reviewed_commit,
        "required_reviews": list(REQUIRED_REVIEWS),
        "review_row_count": len(rows),
        "reviewers": sorted(reviews),
        "reasons": reasons,
        "approved": not reasons,
    }


def current_commit():
    completed = subprocess.run(
        ["git", "-C", str(ROOT), "rev-parse", "HEAD"],
        check=False,
        text=True,
        capture_output=True,
    )
    return completed.stdout.strip() if completed.returncode == 0 else ""


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--document", type=Path, default=DEFAULT_DOCUMENT)
    parser.add_argument("--authority", type=Path, default=DEFAULT_AUTHORITY)
    parser.add_argument("--reviewed-commit", default=current_commit())
    parser.add_argument("--root", type=Path, default=ROOT)
    parser.add_argument("--maximum-age-days", type=float, default=30.0)
    parser.add_argument("--output", type=Path, default=DEFAULT_OUTPUT)
    parser.add_argument(
        "--development",
        action="store_true",
        help="Allow development checkpoints but never mark release ready.",
    )
    args = parser.parse_args()
    result = evaluate(
        args.document,
        args.authority,
        args.reviewed_commit,
        args.root,
        maximum_age_days=args.maximum_age_days,
    )
    result.update(
        {
            "schema": "TAIHE-SENTRY-V016-HUMAN-REVIEW-GATE-002",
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
