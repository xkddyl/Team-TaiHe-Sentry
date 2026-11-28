"""Export actual robot link meshes from the active Isaac stage for RViz."""

from __future__ import annotations

import hashlib
import json
import math
import xml.etree.ElementTree as ET
from datetime import datetime, timezone
from pathlib import Path

import numpy as np
import omni.usd
from pxr import Usd, UsdGeom


ROOT = Path(__file__).resolve().parents[1]
CONFIG = json.loads(
    (ROOT / "config/S_ROS_FUSION_01_V014_2.json").read_text(encoding="utf-8")
)
OUTPUT = ROOT / "runs/robot_model"
VISUAL_ROOT = ROOT / "models/rviz_visual"
LINK_NAMES = (
    "base_link",
    "steer_fl_Link",
    "steer_fr_Link",
    "steer_rl_Link",
    "steer_rr_Link",
    "wheel_fl_Link",
    "wheel_fr_Link",
    "wheel_rl_Link",
    "wheel_rr_Link",
    "yaw1_Link",
    "pitch_Link",
)
LINK_PATHS = {
    name: f"{CONFIG['base_link']}/{name}" for name in LINK_NAMES
}
LINK_PATHS.update(
    {
        "wheel_fl_Link": f"{CONFIG['base_link']}/steer_fl_Link/wheel_fl_Link",
        "wheel_fr_Link": f"{CONFIG['base_link']}/steer_fr_Link/wheel_fr_Link",
        "wheel_rl_Link": f"{CONFIG['base_link']}/steer_rl_Link/wheel_rl_Link",
        "wheel_rr_Link": f"{CONFIG['base_link']}/steer_rr_Link/wheel_rr_Link",
        "pitch_Link": f"{CONFIG['base_link']}/yaw1_Link/pitch_Link",
    }
)
COLORS = {
    "base_link": (0.72, 0.74, 0.78),
    "steer_fl_Link": (0.64, 0.68, 0.72),
    "steer_fr_Link": (0.64, 0.68, 0.72),
    "steer_rl_Link": (0.64, 0.68, 0.72),
    "steer_rr_Link": (0.64, 0.68, 0.72),
    "wheel_fl_Link": (0.16, 0.22, 0.30),
    "wheel_fr_Link": (0.16, 0.22, 0.30),
    "wheel_rl_Link": (0.16, 0.22, 0.30),
    "wheel_rr_Link": (0.16, 0.22, 0.30),
    "yaw1_Link": (0.78, 0.80, 0.84),
    "pitch_Link": (0.78, 0.80, 0.84),
}


def sha256(path):
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def world_matrix(cache, prim):
    return np.asarray(
        cache.GetLocalToWorldTransform(prim), dtype=np.float64
    )


def extract_link_mesh(stage, cache, link_name):
    link_path = LINK_PATHS[link_name]
    link_prim = stage.GetPrimAtPath(link_path)
    if not link_prim or not link_prim.IsValid():
        return None
    link_world = world_matrix(cache, link_prim)
    link_inverse = np.linalg.inv(link_world)
    vertices = []
    faces = []
    mesh_rows = []
    seen_geometry = set()
    offset = 0
    excluded_roots = [
        candidate
        for candidate in LINK_PATHS.values()
        if candidate != link_path
        and candidate.startswith(link_path + "/")
    ]
    for prim in Usd.PrimRange(link_prim):
        if prim.GetTypeName() != "Mesh" or not prim.IsActive():
            continue
        path = str(prim.GetPath())
        if any(
            path == root or path.startswith(root + "/")
            for root in excluded_roots
        ):
            continue
        if "collision" in path.lower() or "spfi" in path.lower():
            continue
        imageable = UsdGeom.Imageable(prim)
        if imageable and imageable.ComputeVisibility() == UsdGeom.Tokens.invisible:
            continue
        mesh = UsdGeom.Mesh(prim)
        points = mesh.GetPointsAttr().Get(Usd.TimeCode.Default())
        counts = mesh.GetFaceVertexCountsAttr().Get()
        indices = mesh.GetFaceVertexIndicesAttr().Get()
        orientation = mesh.GetOrientationAttr().Get()
        if not points or not counts or not indices:
            continue
        point_array = np.asarray(points, dtype=np.float64)
        homogeneous = np.column_stack(
            (point_array, np.ones(len(point_array), dtype=np.float64))
        )
        local = (homogeneous @ (world_matrix(cache, prim) @ link_inverse))[
            :, :3
        ]
        cursor = 0
        mesh_faces = []
        for count in counts:
            count = int(count)
            polygon = [int(value) + offset for value in indices[cursor : cursor + count]]
            cursor += count
            for index in range(1, count - 1):
                triangle = [polygon[0], polygon[index], polygon[index + 1]]
                if len(set(triangle)) == 3:
                    mesh_faces.append(triangle)
        signature = hashlib.sha256(
            local.astype("<f8").tobytes()
            + np.asarray(mesh_faces, dtype="<i4").tobytes()
        ).hexdigest()
        if signature in seen_geometry:
            mesh_rows.append(
                {
                    "path": path,
                    "source_points": len(point_array),
                    "source_faces": len(mesh_faces),
                    "orientation": str(orientation),
                    "duplicate_of_earlier_mesh": True,
                }
            )
            continue
        seen_geometry.add(signature)
        vertices.extend(local.tolist())
        faces.extend(mesh_faces)
        mesh_rows.append(
            {
                "path": path,
                "source_points": len(point_array),
                "source_faces": len(mesh_faces),
                "orientation": str(orientation),
                "duplicate_of_earlier_mesh": False,
            }
        )
        offset += len(point_array)
    if not faces:
        return None
    return {
        "link": link_name,
        "link_path": link_path,
        "vertices": np.asarray(vertices, dtype=np.float64),
        "faces": np.asarray(faces, dtype=np.int32),
        "source_meshes": mesh_rows,
    }


def cluster_decimate(vertices, faces, target_cells=48):
    minimum = vertices.min(axis=0)
    maximum = vertices.max(axis=0)
    diagonal = max(float(np.linalg.norm(maximum - minimum)), 1.0e-6)
    voxel = max(diagonal / target_cells, 0.0015)
    keys = np.floor((vertices - minimum) / voxel).astype(np.int64)
    _, representative = np.unique(keys, axis=0, return_index=True)
    representative = np.sort(representative)
    key_to_new = {
        tuple(keys[index]): new_index
        for new_index, index in enumerate(representative)
    }
    remapped = np.asarray(
        [
            [
                key_to_new.get(tuple(keys[index]), -1)
                for index in face
            ]
            for face in faces
        ],
        dtype=np.int64,
    )
    remapped = remapped[np.all(remapped >= 0, axis=1)]
    remapped = remapped[
        np.array(
            [
                face[0] != face[1]
                and face[1] != face[2]
                and face[0] != face[2]
                for face in remapped
            ],
            dtype=bool,
        )
    ]
    return vertices[representative], remapped.astype(np.int32), voxel


def write_obj(link_name, vertices, faces, directory):
    directory.mkdir(parents=True, exist_ok=True)
    material_name = f"{link_name}_material"
    obj_path = directory / f"{link_name}.obj"
    mtl_path = directory / f"{link_name}.mtl"
    color = COLORS[link_name]
    lines = [
        "# Extracted from the V015.2 Isaac Sim visual stage",
        f"mtllib {mtl_path.name}",
        "o " + link_name,
    ]
    lines.extend(
        "v " + " ".join(f"{float(value):.9f}" for value in point)
        for point in vertices
    )
    lines.append(f"usemtl {material_name}")
    lines.extend(
        "f " + " ".join(str(int(index) + 1) for index in face)
        for face in faces
    )
    obj_path.write_text("\n".join(lines) + "\n", encoding="utf-8")
    mtl_path.write_text(
        f"newmtl {material_name}\n"
        f"Kd {color[0]:.6f} {color[1]:.6f} {color[2]:.6f}\n"
        "Ka 0.05 0.05 0.05\nKs 0.12 0.12 0.12\nNs 24\n"
        "d 1.0\nillum 2\n",
        encoding="utf-8",
    )
    return obj_path, mtl_path


def replace_visuals(source_urdf, output_urdf, model_kind):
    tree = ET.parse(source_urdf)
    root = tree.getroot()
    root.set("name", "Sentry_V015_2")
    for link in root.findall("link"):
        link_name = link.attrib["name"]
        for visual in list(link.findall("visual")):
            link.remove(visual)
        visual = ET.SubElement(link, "visual")
        ET.SubElement(visual, "origin", xyz="0 0 0", rpy="0 0 0")
        geometry = ET.SubElement(visual, "geometry")
        ET.SubElement(
            geometry,
            "mesh",
            filename=(
                "file://"
                + str(VISUAL_ROOT / model_kind / f"{link_name}.obj")
            ),
        )
        material = ET.SubElement(
            visual, "material", name=f"{link_name}_material"
        )
        color = COLORS.get(link_name, (0.7, 0.7, 0.7))
        ET.SubElement(
            material,
            "color",
            rgba=f"{color[0]} {color[1]} {color[2]} 1.0",
        )
    ET.indent(tree, space="  ")
    tree.write(output_urdf, encoding="utf-8", xml_declaration=True)


def main():
    OUTPUT.mkdir(parents=True, exist_ok=True)
    VISUAL_ROOT.mkdir(parents=True, exist_ok=True)
    stage = omni.usd.get_context().get_stage()
    if stage is None:
        raise RuntimeError("No active Isaac Stage")
    cache = UsdGeom.XformCache(Usd.TimeCode.Default())
    extracted = {}
    for link in LINK_NAMES:
        mesh = extract_link_mesh(stage, cache, link)
        if mesh is None:
            raise RuntimeError(f"no visual mesh extracted for {link}")
        extracted[link] = mesh

    source_urdf = ROOT / "models/Sentry_V014_2_RobotModel.urdf"
    high_urdf = ROOT / "models/Sentry_V015_2_RobotModel_high.urdf"
    light_urdf = ROOT / "models/Sentry_V015_2_RobotModel_light.urdf"
    replace_visuals(source_urdf, high_urdf, "high")
    replace_visuals(source_urdf, light_urdf, "light")

    rows = {}
    for link, mesh in extracted.items():
        high_obj, high_mtl = write_obj(
            link, mesh["vertices"], mesh["faces"], VISUAL_ROOT / "high"
        )
        vertices, faces, voxel = cluster_decimate(
            mesh["vertices"], mesh["faces"]
        )
        light_obj, light_mtl = write_obj(
            link, vertices, faces, VISUAL_ROOT / "light"
        )
        bounds_min = mesh["vertices"].min(axis=0)
        bounds_max = mesh["vertices"].max(axis=0)
        rows[link] = {
            "source_meshes": mesh["source_meshes"],
            "source_vertices": int(len(mesh["vertices"])),
            "source_triangles": int(len(mesh["faces"])),
            "bounds_min_m": bounds_min.tolist(),
            "bounds_max_m": bounds_max.tolist(),
            "bounds_size_m": (bounds_max - bounds_min).tolist(),
            "high_obj": str(high_obj),
            "high_obj_sha256": sha256(high_obj),
            "high_mtl_sha256": sha256(high_mtl),
            "light_voxel_m": float(voxel),
            "light_vertices": int(len(vertices)),
            "light_triangles": int(len(faces)),
            "light_obj": str(light_obj),
            "light_obj_sha256": sha256(light_obj),
            "light_mtl_sha256": sha256(light_mtl),
        }
    result = {
        "schema": "S-ROS-FUSION-01-V015-3-ROBOT-MODEL-001",
        "timestamp_utc": datetime.now(timezone.utc).isoformat(),
        "status": "V015_2_ROBOT_VISUAL_EXPORT_PASS",
        "stage": omni.usd.get_context().get_stage_url(),
        "stage_sha256": hashlib.sha256(
            Path(omni.usd.get_context().get_stage_url()).read_bytes()
        ).hexdigest(),
        "link_count": len(rows),
        "source_urdf": str(source_urdf),
        "high_urdf": str(high_urdf),
        "light_urdf": str(light_urdf),
        "default_urdf": str(light_urdf),
        "links": rows,
        "checks": {
            "eleven_links": len(rows) == 11,
            "all_links_have_source_meshes": all(
                bool(row["source_meshes"]) for row in rows.values()
            ),
            "all_links_have_faces": all(
                row["source_triangles"] > 0 and row["light_triangles"] > 0
                for row in rows.values()
            ),
            "light_models_reduce_vertices": all(
                row["light_vertices"] <= row["source_vertices"]
                for row in rows.values()
            ),
            "both_urdfs_created": high_urdf.is_file() and light_urdf.is_file(),
        },
        "scope": (
            "Display-only OBJ export. Physics collisions, masses, inertias, "
            "joints and sensor transforms are unchanged."
        ),
    }
    if not all(result["checks"].values()):
        result["status"] = "V015_2_ROBOT_VISUAL_EXPORT_FAIL"
    (OUTPUT / "RESULT.json").write_text(
        json.dumps(result, indent=2, allow_nan=False) + "\n",
        encoding="utf-8",
    )
    print(json.dumps(result))
    if result["status"].endswith("FAIL"):
        raise SystemExit(1)


main()
