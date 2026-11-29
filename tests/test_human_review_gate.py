import hashlib
import json
import subprocess
import sys
from datetime import datetime, timedelta, timezone
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
REVIEWED_COMMIT = "a" * 40
REQUIRED_IDS = (
    "COORDINATE_CONTRACT",
    "SLAM_TIME_MODEL",
    "TF_GROUND_TRUTH",
    "ICP_DEGENERACY",
    "OCCUPANCY_MODEL",
    "CONTROL_SAFETY",
    "MAP_TRANSACTION",
    "RESEARCH_DESIGN",
)


def write_policy(tmp_path):
    policy = {
        "schema": "TAIHE-SENTRY-HUMAN-REVIEW-AUTHORITY-001",
        "reviewers": [
            {
                "id": "advisor_01",
                "display_name": "Test Advisor",
                "authorized": True,
            }
        ],
    }
    path = tmp_path / "authority.json"
    path.write_text(json.dumps(policy), encoding="utf-8")
    return path


def write_review(tmp_path, **overrides):
    evidence = tmp_path / "review-evidence.json"
    evidence.write_text('{"status":"PASS"}\n', encoding="utf-8")
    evidence_hash = hashlib.sha256(evidence.read_bytes()).hexdigest()
    now = datetime.now(timezone.utc).replace(microsecond=0)
    values = {
        "status": "APPROVED",
        "reviewer": "advisor_01",
        "reviewed_at": now.isoformat(),
        "conclusion": "APPROVED",
        "reviewed_commit": REVIEWED_COMMIT,
        "evidence": evidence.name,
        "evidence_hash": evidence_hash,
    }
    values.update(overrides)
    rows = []
    for review_id in REQUIRED_IDS:
        rows.append(
            "| {id} | {id} | {reviewer} | {reviewed_at} | {conclusion} | "
            "{reviewed_commit} | {evidence} | {evidence_hash} |".format(
                id=review_id, **values
            )
        )
    document = (
        "审核状态：`{status}`\n\n"
        "<!-- required-reviews: {required} -->\n\n"
        "| 审核ID | 审核项 | 复核人ID | 日期(UTC) | 结论 | 审核提交 | "
        "证据 | 证据SHA256 |\n"
        "| --- | --- | --- | --- | --- | --- | --- | --- |\n"
        "{rows}\n"
    ).format(
        status=values["status"],
        required=", ".join(REQUIRED_IDS),
        rows="\n".join(rows),
    )
    path = tmp_path / "review.md"
    path.write_text(document, encoding="utf-8")
    return path


def invoke(tmp_path, document, *extra):
    output = tmp_path / "gate.json"
    completed = subprocess.run(
        [
            sys.executable,
            str(ROOT / "scripts/check_human_review_gate.py"),
            "--document",
            str(document),
            "--authority",
            str(write_policy(tmp_path)),
            "--reviewed-commit",
            REVIEWED_COMMIT,
            "--root",
            str(tmp_path),
            "--output",
            str(output),
            *extra,
        ],
        check=False,
        capture_output=True,
        text=True,
    )
    return completed, json.loads(output.read_text(encoding="utf-8"))


def test_human_review_gate_fails_closed_on_invalid_or_unapproved_records(
    tmp_path,
):
    empty = tmp_path / "empty.md"
    empty.write_text("", encoding="utf-8")
    completed, result = invoke(tmp_path, empty)
    assert completed.returncode == 1
    assert result["release_gate"] == "BLOCKED"
    assert result["reasons"]

    header_only = tmp_path / "header-only.md"
    header_only.write_text(
        "审核状态：`APPROVED`\n\n"
        "| 审核ID | 审核项 | 复核人ID | 日期(UTC) | 结论 | 审核提交 | "
        "证据 | 证据SHA256 |\n"
        "| --- | --- | --- | --- | --- | --- | --- | --- |\n",
        encoding="utf-8",
    )
    completed, result = invoke(tmp_path, header_only)
    assert completed.returncode == 1
    assert "missing review: COORDINATE_CONTRACT" in result["reasons"]

    rejected = write_review(tmp_path, conclusion="REJECTED")
    completed, result = invoke(tmp_path, rejected)
    assert completed.returncode == 1
    assert any(
        "COORDINATE_CONTRACT conclusion" in item for item in result["reasons"]
    )

    unknown_reviewer = write_review(tmp_path, reviewer="unknown")
    completed, result = invoke(tmp_path, unknown_reviewer)
    assert completed.returncode == 1
    assert any(
        "reviewer is not authorized" in item for item in result["reasons"]
    )

    wrong_commit = write_review(tmp_path, reviewed_commit="b" * 40)
    completed, result = invoke(tmp_path, wrong_commit)
    assert completed.returncode == 1
    assert any(
        "reviewed commit mismatch" in item for item in result["reasons"]
    )

    expired = write_review(
        tmp_path,
        reviewed_at=(
            datetime.now(timezone.utc) - timedelta(days=400)
        ).isoformat(),
    )
    completed, result = invoke(tmp_path, expired)
    assert completed.returncode == 1
    assert any("review expired" in item for item in result["reasons"])

    bad_evidence = write_review(tmp_path, evidence_hash="0" * 64)
    completed, result = invoke(tmp_path, bad_evidence)
    assert completed.returncode == 1
    assert any("evidence hash mismatch" in item for item in result["reasons"])


def test_human_review_gate_allows_only_complete_valid_approval(tmp_path):
    document = write_review(tmp_path)
    completed, result = invoke(tmp_path, document)
    assert completed.returncode == 0
    assert result["release_gate"] == "PASS"
    assert result["approved"] is True
    assert result["reasons"] == []

    dev_root = tmp_path / "development"
    dev_root.mkdir()
    development, blocked = invoke(
        dev_root,
        dev_root / "does-not-exist.md",
        "--development",
    )
    assert development.returncode == 0
    assert blocked["release_gate"] == "BLOCKED"
    assert blocked["result"] == "DEVELOPMENT_ONLY_HUMAN_REVIEW_PENDING"


def test_github_release_entry_runs_gate_before_mutating_remote_state():
    script = (ROOT / "scripts/create_github_release.sh").read_text(
        encoding="utf-8"
    )
    gate_index = script.index("RELEASE_READINESS_GATE.sh")
    release_index = script.index("gh release create")
    assert gate_index < release_index
