"""Apply a persisted calibration-board pose from runtime/calibration_board.json."""

from __future__ import annotations

import json
import math
import sys
from datetime import datetime, timezone
from pathlib import Path

import omni.usd
from pxr import Gf, UsdGeom


ROOT = Path(__file__).resolve().parents[1]
PACKAGE = Path("/home/xkddyl/RoboMaster/OpenCalib_Isaac")
CONFIG = json.loads(
    (ROOT / "config/S_ROS_FUSION_01_V014_2_OPENCALIB.json").read_text(
        encoding="utf-8"
    )
)
REQUEST = ROOT / "runtime/calibration_board.json"
OUTPUT = ROOT / "runs/opencalib_scene/BOARD_STATE.json"


async def main():
    import isaacsim.core.experimental.utils.app as app_utils

    sys.path.insert(0, str(PACKAGE / "scripts"))
    import isaac_tools

    request = json.loads(REQUEST.read_text(encoding="utf-8"))
    board_id = str(request["board_id"])
    stage = omni.usd.get_context().get_stage()
    if stage is None:
        raise RuntimeError("No active Stage")
    if str(Path(omni.usd.get_context().get_stage_url()).resolve()) != str(
        Path(CONFIG["scene"]).resolve()
    ):
        raise RuntimeError("OpenCalib scene is not active")
    target_path = CONFIG["boards"][board_id]
    for path in CONFIG["boards"].values():
        prim = stage.GetPrimAtPath(path)
        if prim and prim.IsValid():
            prim.SetActive(path == target_path)
    prim = stage.GetPrimAtPath(target_path)
    if not prim or not prim.IsValid():
        raise RuntimeError(f"missing calibration board prim: {target_path}")
    position = tuple(float(v) for v in request["position_m"])
    yaw = float(request["yaw_deg"])
    height = float(request["height_m"])
    slider_rotation = tuple(
        float(value)
        for value in request.get(
            "slider_rotation_xyz_deg",
            [request.get("roll_deg", 0.0), request.get("pitch_deg", 0.0), 0.0],
        )
    )
    if len(slider_rotation) != 3 or any(
        not math.isfinite(value) for value in (*position, yaw, height, *slider_rotation)
    ):
        raise ValueError("board pose and rotations must be finite")
    xform = UsdGeom.Xformable(prim)
    xform.ClearXformOpOrder()
    xform.AddTranslateOp().Set(Gf.Vec3d(*position))
    xform.AddRotateZOp().Set(yaw)
    isaac_tools.set_height(target_path, height, stage=stage)
    slider = UsdGeom.Xformable(stage.GetPrimAtPath(target_path + "/Slider"))
    slider.ClearXformOpOrder()
    slider.AddTranslateOp().Set(Gf.Vec3d(0, 0, height))
    slider.AddRotateXYZOp().Set(Gf.Vec3f(*slider_rotation))
    await app_utils.update_app_async(steps=20)
    result = {
        "schema": "S-ROS-FUSION-01-V015-3-BOARD-STATE-001",
        "timestamp_utc": datetime.now(timezone.utc).isoformat(),
        "board_id": board_id,
        "prim": target_path,
        "position_m": list(position),
        "yaw_deg": yaw,
        "height_m": height,
        "slider_rotation_xyz_deg": list(slider_rotation),
        "active": bool(prim.IsActive()),
        "printed_center_world_m": isaac_tools.printed_point_world(
            target_path, 0.0, 0.0, stage=stage
        ),
    }
    OUTPUT.parent.mkdir(parents=True, exist_ok=True)
    OUTPUT.write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(result))


await main()
