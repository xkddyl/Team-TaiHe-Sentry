import json
from pathlib import Path
import pytest
from tools.analyze_dynamics_review import analyze

ROOT = Path(__file__).resolve().parents[1]


@pytest.mark.parametrize("mode", ["missing", "nan", "reverse"])
def test_invalid_physical_records_rejected(tmp_path, mode):
    source = ROOT / "runs/dynamics_03"
    (tmp_path/"protocol.json").write_bytes((source/"protocol.json").read_bytes())
    rows = [json.loads(line) for line in (source/"samples.jsonl").read_text().splitlines()]
    if mode=="missing":
        rows.pop(0)
    elif mode=="nan":
        rows[0]["position"][0]=float("nan")
    else:
        rows[1]["time"]=-1
    (tmp_path/"samples.jsonl").write_text("\n".join(json.dumps(r) for r in rows))
    with pytest.raises(ValueError):
        analyze(tmp_path)


@pytest.mark.parametrize("mode", ["shift", "unexpected"])
def test_shifted_or_unregistered_series_rejected(tmp_path, mode):
    source=ROOT/"runs/dynamics_03"
    (tmp_path/"protocol.json").write_bytes((source/"protocol.json").read_bytes())
    rows=[json.loads(line) for line in (source/"samples.jsonl").read_text().splitlines()]
    if mode=="shift":
        for row in rows:
            row["time"]+=1
    else:
        rows.append({**rows[0],"mass":7})
    (tmp_path/"samples.jsonl").write_text("\n".join(json.dumps(r) for r in rows))
    with pytest.raises((ValueError,AssertionError)):
        analyze(tmp_path)
