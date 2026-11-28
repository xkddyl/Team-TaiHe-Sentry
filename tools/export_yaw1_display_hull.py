"""Export a low-poly yaw1 display hull for RViz without changing simulation."""

from __future__ import annotations

import json
from pathlib import Path

import numpy as np
import omni.usd
from pxr import Usd, UsdGeom
from scipy.spatial import ConvexHull


ROOT = Path(__file__).resolve().parents[1]
OUTPUT = ROOT / "assets/display/yaw1_display_hull.obj"
REPORT = ROOT / "runs/rviz_cylinder/YAW1_HULL_EXPORT.json"
LINK_PATH = "/Sentry/Geometry/base_link/yaw1_Link"
MESH_PATHS = (
    "/Sentry/Geometry/base_link/yaw1_Link/yaw1_Link/yaw1_Link",
    "/Sentry/Geometry/base_link/yaw1_Link/yaw2_Link/yaw2_Link/yaw2_Link",
)


stage = omni.usd.get_context().get_stage()
if stage is None:
    raise RuntimeError("No active Stage")
cache = UsdGeom.XformCache(Usd.TimeCode.Default())
link_prim = stage.GetPrimAtPath(LINK_PATH)
link_matrix = cache.GetLocalToWorldTransform(link_prim)
world_to_link = link_matrix.GetInverse()
chunks = []
source_counts = {}
for path in MESH_PATHS:
    prim = stage.GetPrimAtPath(path)
    if not prim or not prim.IsValid():
        continue
    mesh = UsdGeom.Mesh(prim)
    points = np.asarray(mesh.GetPointsAttr().Get(), dtype=float)
    if len(points) == 0:
        continue
    matrix = cache.GetLocalToWorldTransform(prim) * world_to_link
    homogeneous = np.column_stack((points, np.ones(len(points))))
    a = np.asarray(matrix)
    local = (homogeneous @ a).T[:3].T
    chunks.append(local)
    source_counts[path] = len(points)
if not chunks:
    raise RuntimeError("no yaw1 visual mesh points found")
points = np.concatenate(chunks, axis=0)
hull = ConvexHull(points)
vertices = points[hull.vertices]
remap = {source: index + 1 for index, source in enumerate(hull.vertices)}
OUTPUT.parent.mkdir(parents=True, exist_ok=True)
lines = ["# V014.2 RViz display hull; simulation geometry unchanged"]
for vertex in vertices:
    lines.append(
        "v " + " ".join(f"{float(value):.9f}" for value in vertex)
    )
for simplex in hull.simplices:
    lines.append(
        "f " + " ".join(str(remap[int(index)]) for index in simplex)
    )
OUTPUT.write_text("\n".join(lines) + "\n", encoding="utf-8")
result = {
    "status": "YAW1_DISPLAY_HULL_EXPORT_PASS",
    "output": str(OUTPUT),
    "source_mesh_point_counts": source_counts,
    "source_points_total": int(len(points)),
    "hull_vertices": int(len(hull.vertices)),
    "hull_faces": int(len(hull.simplices)),
    "local_min_m": points.min(axis=0).tolist(),
    "local_max_m": points.max(axis=0).tolist(),
    "physics_or_collision_changed": False,
}
REPORT.parent.mkdir(parents=True, exist_ok=True)
REPORT.write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
print(json.dumps(result))
