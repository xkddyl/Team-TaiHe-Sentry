"""Read the current live V014 articulation feedback without changing it."""

from __future__ import annotations

import json
from datetime import datetime, timezone
from pathlib import Path

import omni.timeline
import omni.usd


ROOT = Path(
    "/home/xkddyl/RoboMaster/Sentinel/sentryusd/Sentry/Sentry/urdf/"
    "Sentry_fixed_2/mid360_specialist_20261106/generated/"
    "S-ROS-FUSION-01-V015-3"
)
CONFIG = json.loads(
    (ROOT / "config/S_ROS_FUSION_01_V014_2.json").read_text(encoding="utf-8")
)
OUTPUT = ROOT / "runs/robot_model/ISAAC_ARTICULATION.json"


async def main():
    from isaacsim.core.experimental.prims import Articulation
    from isaacsim.core.simulation_manager import SimulationManager

    stage = omni.usd.get_context().get_stage()
    allowed_scenes = {
        Path(CONFIG["scene"]).resolve(),
        Path(CONFIG["mapping_scene"]).resolve(),
    }
    if (
        not stage
        or Path(omni.usd.get_context().get_stage_url()).resolve()
        not in allowed_scenes
    ):
        raise RuntimeError("V015.2 robot scene must be active")
    if not omni.timeline.get_timeline_interface().is_playing():
        raise RuntimeError("V014 timeline must be playing for live feedback capture")
    art = Articulation(CONFIG["base_link"])
    names = [str(name) for name in art.dof_names]
    q = art.get_dof_positions().numpy()[0].astype(float)
    dq = art.get_dof_velocities().numpy()[0].astype(float)
    effort = art.get_dof_projected_joint_forces().numpy()[0].astype(float)
    result = {
        "schema": "S-ROS-FUSION-01-V015-3-ISAAC-ARTICULATION-001",
        "timestamp_utc": datetime.now(timezone.utc).isoformat(),
        "simulation_time_s": float(SimulationManager.get_simulation_time()),
        "names": names,
        "position": q.tolist(),
        "velocity": dq.tolist(),
        "effort": effort.tolist(),
    }
    OUTPUT.parent.mkdir(parents=True, exist_ok=True)
    OUTPUT.write_text(
        json.dumps(result, indent=2, allow_nan=False) + "\n",
        encoding="utf-8",
    )
    print(json.dumps(result))


await main()
