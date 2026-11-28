"""Capture live articulation state and a diagnostic view of the calibration scene."""

from __future__ import annotations

import json
from pathlib import Path

import omni.usd


ROOT = Path(__file__).resolve().parents[1]
OUTPUT_JSON = ROOT / "runs/opencalib_scene/LIVE_ARTICULATION.json"
OUTPUT_IMAGE = ROOT / "runs/opencalib_scene/GLOBAL_DIAGNOSTIC.png"


async def main():
    import isaacsim.core.experimental.utils.app as app_utils
    from isaacsim.core.experimental.prims import Articulation
    from isaacsim.core.rendering_manager import ViewportManager
    from isaacsim.core.simulation_manager import SimulationManager
    from omni.kit.viewport.utility import (
        capture_viewport_to_file,
        get_active_viewport,
    )

    stage = omni.usd.get_context().get_stage()
    if stage is None:
        raise RuntimeError("No active Stage")
    art = Articulation("/Sentry/Geometry/base_link")
    positions, orientations = art.get_world_poses()
    q = art.get_dof_positions().numpy()[0].astype(float)
    dq = art.get_dof_velocities().numpy()[0].astype(float)
    result = {
        "stage": omni.usd.get_context().get_stage_url(),
        "simulation_time_s": float(SimulationManager.get_simulation_time()),
        "world_positions": positions.numpy().astype(float).tolist(),
        "world_orientations_wxyz": orientations.numpy().astype(float).tolist(),
        "dof_names": [str(name) for name in art.dof_names],
        "dof_positions": q.tolist(),
        "dof_velocities": dq.tolist(),
    }
    OUTPUT_JSON.parent.mkdir(parents=True, exist_ok=True)
    OUTPUT_JSON.write_text(
        json.dumps(result, indent=2, allow_nan=False) + "\n",
        encoding="utf-8",
    )
    ViewportManager.set_resolution((1280, 720))
    ViewportManager.set_camera_view(
        "/OmniverseKit_Persp",
        eye=[7.2, -5.8, 3.0],
        target=[4.85, -1.1, 0.7],
    )
    await app_utils.update_app_async(steps=24)
    await capture_viewport_to_file(
        get_active_viewport(),
        file_path=str(OUTPUT_IMAGE),
        is_hdr=False,
    ).wait_for_result()
    print(json.dumps(result))


await main()
