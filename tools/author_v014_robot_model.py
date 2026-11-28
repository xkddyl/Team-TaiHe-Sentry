#!/usr/bin/env python3
"""Generate the RViz RobotModel URDF from the live V014 joint-frame audit."""

from __future__ import annotations

import json
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation


ROOT = Path(__file__).resolve().parents[1]
BASELINE = ROOT / "runs/v014_baseline/RESULT.json"
OUTPUT = ROOT / "models/Sentry_V014_2_RobotModel.urdf"


def add_visual(link, name, shape, origin=(0.0, 0.0, 0.0), rpy=(0.0, 0.0, 0.0)):
    visual = ET.SubElement(link, "visual")
    ET.SubElement(
        visual,
        "origin",
        xyz=" ".join(f"{float(value):.12g}" for value in origin),
        rpy=" ".join(f"{float(value):.12g}" for value in rpy),
    )
    geometry = ET.SubElement(visual, "geometry")
    shape_name, dimensions = shape
    attributes = {
        key: (
            value
            if isinstance(value, str)
            else f"{float(value):.12g}"
        )
        for key, value in dimensions.items()
    }
    ET.SubElement(geometry, shape_name, **attributes)
    material = ET.SubElement(visual, "material", name=f"{name}_material")
    ET.SubElement(
        material,
        "color",
        rgba="0.25 0.65 0.95 1.0" if "wheel" in name else "0.72 0.76 0.82 1.0",
    )


def main():
    baseline = json.loads(BASELINE.read_text(encoding="utf-8"))
    if baseline["status"] != "V014_ARTICULATION_BASELINE_PASS":
        raise RuntimeError("A passing V014 baseline audit is required")
    joint_rows = {row["name"]: row for row in baseline["joints"]}
    robot = ET.Element("robot", name="Sentry_V014")

    link_specs = {
        "base_link": (
            ("box", {"size": "0.48 0.38 0.10"}),
            (0.0, 0.0, 0.0),
            (0.0, 0.0, 0.0),
        ),
        "steer_fl_Link": (
            ("box", {"size": "0.055 0.055 0.11"}),
            (0.0, 0.0, -0.025),
            (0.0, 0.0, 0.0),
        ),
        "steer_fr_Link": (
            ("box", {"size": "0.055 0.055 0.11"}),
            (0.0, 0.0, -0.025),
            (0.0, 0.0, 0.0),
        ),
        "steer_rl_Link": (
            ("box", {"size": "0.055 0.055 0.11"}),
            (0.0, 0.0, -0.025),
            (0.0, 0.0, 0.0),
        ),
        "steer_rr_Link": (
            ("box", {"size": "0.055 0.055 0.11"}),
            (0.0, 0.0, -0.025),
            (0.0, 0.0, 0.0),
        ),
        "wheel_fl_Link": (
            ("cylinder", {"radius": "0.0525", "length": "0.015"}),
            (0.0, 0.0, 0.0),
            (np.pi / 2.0, 0.0, 0.0),
        ),
        "wheel_fr_Link": (
            ("cylinder", {"radius": "0.0525", "length": "0.015"}),
            (0.0, 0.0, 0.0),
            (np.pi / 2.0, 0.0, 0.0),
        ),
        "wheel_rl_Link": (
            ("cylinder", {"radius": "0.0525", "length": "0.015"}),
            (0.0077566798, 0.0008, 0.0063114134),
            (np.pi / 2.0, 0.0, 0.0),
        ),
        "wheel_rr_Link": (
            ("cylinder", {"radius": "0.0525", "length": "0.015"}),
            (0.0, 0.0, 0.0),
            (np.pi / 2.0, 0.0, 0.0),
        ),
        "yaw1_Link": (
            (
                "mesh",
                {
                    "filename": (
                        "file://"
                        + str(ROOT / "assets/display/yaw1_display_hull.obj")
                    )
                },
            ),
            (0.0, 0.0, 0.0),
            (0.0, 0.0, 0.0),
        ),
        "pitch_Link": (
            ("box", {"size": "0.28 0.16 0.13"}),
            (0.0, 0.0, 0.0),
            (0.0, 0.0, 0.0),
        ),
    }
    for name, (shape, origin, rpy) in link_specs.items():
        link = ET.SubElement(robot, "link", name=name)
        add_visual(link, name, shape, origin, rpy)

    parent_child = {
        "steer_fl_joint": ("base_link", "steer_fl_Link"),
        "wheel_fl_joint": ("steer_fl_Link", "wheel_fl_Link"),
        "steer_fr_joint": ("base_link", "steer_fr_Link"),
        "wheel_fr_joint": ("steer_fr_Link", "wheel_fr_Link"),
        "steer_rl_joint": ("base_link", "steer_rl_Link"),
        "wheel_rl_joint": ("steer_rl_Link", "wheel_rl_Link"),
        "steer_rr_joint": ("base_link", "steer_rr_Link"),
        "wheel_rr_joint": ("steer_rr_Link", "wheel_rr_Link"),
        "yaw1_joint": ("base_link", "yaw1_Link"),
        "pitch_joint": ("yaw1_Link", "pitch_Link"),
    }
    for joint_name, (parent_name, child_name) in parent_child.items():
        row = joint_rows[joint_name]
        matrix = np.asarray(row["body1_relative_to_body0"], dtype=float)
        translation = matrix[:3, 3]
        rpy = Rotation.from_matrix(matrix[:3, :3]).as_euler("xyz")
        axis = row["axis_in_child_frame_at_zero"]
        joint_type = (
            "continuous"
            if joint_name.startswith("wheel_")
            else "revolute"
        )
        joint = ET.SubElement(
            robot, "joint", name=joint_name, type=joint_type
        )
        ET.SubElement(
            joint,
            "origin",
            xyz=" ".join(f"{float(value):.12g}" for value in translation),
            rpy=" ".join(f"{float(value):.12g}" for value in rpy),
        )
        ET.SubElement(joint, "parent", link=parent_name)
        ET.SubElement(joint, "child", link=child_name)
        ET.SubElement(
            joint,
            "axis",
            xyz=" ".join(f"{float(value):.12g}" for value in axis),
        )
        if joint_type == "revolute":
            ET.SubElement(
                joint,
                "limit",
                lower="-3.14159265359",
                upper="3.14159265359",
                effort="8.0",
                velocity="5.0",
            )

    OUTPUT.parent.mkdir(parents=True, exist_ok=True)
    tree = ET.ElementTree(robot)
    ET.indent(tree, space="  ")
    tree.write(OUTPUT, encoding="utf-8", xml_declaration=True)
    print(OUTPUT)


if __name__ == "__main__":
    main()
