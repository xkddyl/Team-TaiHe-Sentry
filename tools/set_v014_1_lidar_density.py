"""Apply a session-layer RTX LiDAR density candidate for A/B testing."""

from __future__ import annotations

import json
from datetime import datetime, timezone
from pathlib import Path

import omni.usd
from pxr import Sdf, Usd


ROOT = Path(__file__).resolve().parents[1]
CONFIG = json.loads(
    (ROOT / "config/lidar_scan_tuning.json").read_text(encoding="utf-8")
)
LIDAR = (
    "/Sentry/Geometry/base_link/yaw1_Link/MID360_Mount/"
    "mid360_link/MID360_RTX"
)
ATTR = "omni:sensor:Core:numRaysPerLine"
OUTPUT = ROOT / "runs/v014_1_fusion/LIDAR_DENSITY_APPLIED.json"


async def main():
    stage = omni.usd.get_context().get_stage()
    if stage is None:
        raise RuntimeError("No active USD stage")
    prim = stage.GetPrimAtPath(LIDAR)
    if not prim or not prim.IsValid():
        raise RuntimeError(f"LiDAR prim missing: {LIDAR}")
    test_override = ROOT / "runtime/lidar_test_rays.txt"
    rays = int(
        test_override.read_text(encoding="utf-8").strip()
        if test_override.is_file()
        else CONFIG["candidate_v014_1"]["num_rays_per_line"]
    )
    lines = int(CONFIG["candidate_v014_1"]["num_lines"])
    if not 500 <= rays <= 2000:
        raise ValueError("Density candidate outside supported test range")
    attr = prim.GetAttribute(ATTR)
    before = list(attr.Get() or [])
    session = stage.GetSessionLayer()
    with Usd.EditContext(stage, session):
        if not attr or not attr.IsValid():
            attr = prim.CreateAttribute(ATTR, Sdf.ValueTypeNames.IntArray)
        attr.Set([rays] * lines)
    after = list(attr.Get() or [])
    OUTPUT.parent.mkdir(parents=True, exist_ok=True)
    result = {
        "schema": "S-ROS-FUSION-01-V015-3-LIDAR-DENSITY-APPLIED-001",
        "timestamp_utc": datetime.now(timezone.utc).isoformat(),
        "stage": omni.usd.get_context().get_stage_url(),
        "prim": LIDAR,
        "attribute": ATTR,
        "before": before,
        "after": after,
        "rays_per_line": rays,
        "lines": lines,
        "emitter_rays_per_frame": rays * lines,
        "persistent": False,
        "note": "Session-layer experiment only; no Stage save is performed.",
    }
    OUTPUT.write_text(
        json.dumps(result, indent=2) + "\n", encoding="utf-8"
    )
    print(json.dumps(result))


await main()
