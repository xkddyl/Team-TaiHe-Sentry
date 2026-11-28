#!/usr/bin/env python3
"""Render the reconstructed light URDF from live TF using VTK offscreen."""

from __future__ import annotations

import json
import math
import time
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import rclpy
import vtk
from rclpy.duration import Duration
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener


ROOT = Path(__file__).resolve().parents[1]
URDF = ROOT / "models/Sentry_V015_2_RobotModel_light.urdf"
OUTPUT = ROOT / "runs/robot_model/render"


def matrix_from_transform(transform):
    translation = transform.transform.translation
    rotation = transform.transform.rotation
    x, y, z, w = rotation.x, rotation.y, rotation.z, rotation.w
    matrix = np.eye(4)
    matrix[:3, :3] = [
        [
            1 - 2 * (y * y + z * z),
            2 * (x * y - z * w),
            2 * (x * z + y * w),
        ],
        [
            2 * (x * y + z * w),
            1 - 2 * (x * x + z * z),
            2 * (y * z - x * w),
        ],
        [
            2 * (x * z - y * w),
            2 * (y * z + x * w),
            1 - 2 * (x * x + y * y),
        ],
    ]
    matrix[:3, 3] = [
        translation.x,
        translation.y,
        translation.z,
    ]
    return matrix


def vtk_matrix(matrix):
    result = vtk.vtkMatrix4x4()
    for row in range(4):
        for column in range(4):
            result.SetElement(row, column, float(matrix[row, column]))
    return result


def main():
    tree = ET.parse(URDF)
    links = {}
    for link in tree.getroot().findall("link"):
        name = link.attrib["name"]
        visual = link.find("visual")
        mesh = visual.find("geometry/mesh").attrib["filename"]
        if not mesh.startswith("file://"):
            raise RuntimeError(f"expected absolute mesh URI: {mesh}")
        color_node = visual.find("material/color")
        rgba = (
            [float(value) for value in color_node.attrib["rgba"].split()]
            if color_node is not None
            else [0.7, 0.72, 0.76, 1.0]
        )
        links[name] = {"mesh": mesh[7:], "rgba": rgba}

    rclpy.init()
    node = rclpy.create_node("v015_2_robot_visual_renderer")
    buffer = Buffer(cache_time=Duration(seconds=10.0))
    TransformListener(buffer, node)
    deadline = time.monotonic() + 15.0
    transforms = {}
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
        try:
            for name in links:
                transform = buffer.lookup_transform(
                    "base_link", name, Time(), timeout=Duration(seconds=0.05)
                )
                transforms[name] = matrix_from_transform(transform)
            if len(transforms) == len(links):
                break
        except Exception:
            transforms.clear()
    if len(transforms) != len(links):
        raise RuntimeError(
            f"live TF incomplete: {sorted(set(links) - set(transforms))}"
        )

    renderer = vtk.vtkRenderer()
    renderer.SetBackground(0.96, 0.96, 0.94)
    for name, row in links.items():
        reader = vtk.vtkOBJReader()
        reader.SetFileName(row["mesh"])
        reader.Update()
        mapper = vtk.vtkPolyDataMapper()
        mapper.SetInputConnection(reader.GetOutputPort())
        actor = vtk.vtkActor()
        actor.SetMapper(mapper)
        actor.SetUserMatrix(vtk_matrix(transforms[name]))
        actor.GetProperty().SetColor(*row["rgba"][:3])
        actor.GetProperty().SetSpecular(0.2)
        actor.GetProperty().SetSpecularPower(18.0)
        renderer.AddActor(actor)
    renderer.ResetCamera()
    camera = renderer.GetActiveCamera()
    camera.Elevation(20.0)
    camera.Azimuth(32.0)
    camera.Dolly(0.82)
    renderer.ResetCameraClippingRange()

    window = vtk.vtkRenderWindow()
    window.SetOffScreenRendering(1)
    window.SetSize(1600, 1000)
    window.AddRenderer(renderer)
    window.Render()
    OUTPUT.mkdir(parents=True, exist_ok=True)
    image = vtk.vtkWindowToImageFilter()
    image.SetInput(window)
    image.Update()
    writer = vtk.vtkPNGWriter()
    output = OUTPUT / "V015_2_ROBOT_MODEL_ISO.png"
    writer.SetFileName(str(output))
    writer.SetInputConnection(image.GetOutputPort())
    writer.Write()
    window.Finalize()
    node.destroy_node()
    rclpy.shutdown()
    payload = {
        "schema": "S-ROS-FUSION-01-V015-3-ROBOT-RENDER-001",
        "status": "V015_2_ROBOT_MODEL_RENDER_PASS",
        "urdf": str(URDF),
        "source_tf": "live base_link to each URDF link",
        "link_count": len(links),
        "screenshot": str(output),
        "renderer": "VTK offscreen, light model",
    }
    (OUTPUT / "RESULT.json").write_text(
        json.dumps(payload, indent=2) + "\n", encoding="utf-8"
    )
    print(json.dumps(payload))


if __name__ == "__main__":
    main()
