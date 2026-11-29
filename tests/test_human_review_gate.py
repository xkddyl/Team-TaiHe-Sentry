import json
import subprocess
import sys
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]


def test_human_review_gate_blocks_release_but_allows_development(tmp_path):
    document = tmp_path / "review.md"
    document.write_text(
        "状态：`PENDING_HUMAN_REVIEW`\n\n"
        "| 项目 | 复核人 | 日期 | 结论 |\n"
        "| --- | --- | --- | --- |\n"
        "| 坐标变换 |  |  |  |\n",
        encoding="utf-8",
    )
    output = tmp_path / "gate.json"
    base = [
        sys.executable,
        str(ROOT / "scripts/check_human_review_gate.py"),
        "--document",
        str(document),
        "--output",
        str(output),
    ]
    release = subprocess.run(base, check=False, capture_output=True, text=True)
    assert release.returncode == 1
    assert json.loads(output.read_text())["release_gate"] == "BLOCKED"
    development = subprocess.run(
        [*base, "--development"],
        check=False,
        capture_output=True,
        text=True,
    )
    assert development.returncode == 0
    assert json.loads(output.read_text())["result"] == (
        "DEVELOPMENT_ONLY_HUMAN_REVIEW_PENDING"
    )
