"""Read authored world transforms for V014.2 calibration placement."""

from __future__ import annotations

import json
from datetime import datetime, timezone
from pathlib import Path

import omni.usd
from pxr import Gf, Usd, UsdGeom


ROOT = Path(__file__).resolve().parents[1]
OUTPUT = ROOT / "runs/opencalib_scene/SENSOR_WORLD_POSE.json"
PATHS = {
    "base_link": "/Sentry/Geometry/base_link",
    "camera_link": "/Sentry/Geometry/base_link/yaw1_Link/pitch_Link/camera_link",
    "camera_optical": (
        "/Sentry/Geometry/base_link/yaw1_Link/pitch_Link/"
        "camera_link/camera_optical"
    ),
    "mid360_link": (
        "/Sentry/Geometry/base_link/yaw1_Link/MID360_Mount/mid360_link"
    ),
    "lidar": (
        "/Sentry/Geometry/base_link/yaw1_Link/MID360_Mount/"
        "mid360_link/MID360_RTX"
    ),
    "imu": (
        "/Sentry/Geometry/base_link/yaw1_Link/MID360_Mount/"
        "mid360_link/imu_link/imu_sensor"
    ),
}


async def main():
    stage = omni.usd.get_context().get_stage()
    if stage is None:
        raise RuntimeError("No active Stage")
    cache = UsdGeom.XformCache(Usd.TimeCode.Default())
    result = {
        "schema": "S-ROS-FUSION-01-V015-3-SENSOR-WORLD-POSE-001",
        "timestamp_utc": datetime.now(timezone.utc).isoformat(),
        "stage": omni.usd.get_context().get_stage_url(),
        "prims": {},
    }
    for name, path in PATHS.items():
        prim = stage.GetPrimAtPath(path)
        if not prim or not prim.IsValid():
            result["prims"][name] = {"path": path, "present": False}
            continue
        matrix = cache.GetLocalToWorldTransform(prim)
        result["prims"][name] = {
            "path": path,
            "present": True,
            "eye_m": list(matrix.Transform(Gf.Vec3d(0, 0, 0))),
            "forward_world": list(matrix.TransformDir(Gf.Vec3d(0, 0, -1))),
            "right_world": list(matrix.TransformDir(Gf.Vec3d(1, 0, 0))),
            "up_world": list(matrix.TransformDir(Gf.Vec3d(0, 1, 0))),
            "matrix": [[float(matrix[r][c]) for c in range(4)] for r in range(4)],
        }
    OUTPUT.parent.mkdir(parents=True, exist_ok=True)
    OUTPUT.write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(result))


await main()
