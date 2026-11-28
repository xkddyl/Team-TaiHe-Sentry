"""Run the shipped OpenCalib USD validation inside Isaac Sim."""

from __future__ import annotations

import json
import sys
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
PACKAGE = Path("/home/xkddyl/RoboMaster/OpenCalib_Isaac")
OUTPUT = ROOT / "runs/opencalib_import/USD_VALIDATION.json"


async def main():
    import omni.kit.app

    sys.path.insert(0, str(PACKAGE / "scripts"))
    from validate_package import validate

    report = validate(PACKAGE)
    report["isaac_process"] = True
    report["kit_build_version"] = omni.kit.app.get_app().get_build_version()
    report["scope"] = (
        "OpenUSD topology and dependencies inside Isaac process; "
        "RTX and PhysX exercised separately"
    )
    OUTPUT.parent.mkdir(parents=True, exist_ok=True)
    OUTPUT.write_text(
        json.dumps(report, indent=2, ensure_ascii=False) + "\n",
        encoding="utf-8",
    )
    print(json.dumps({"status": report["status"], "output": str(OUTPUT)}))


await main()
