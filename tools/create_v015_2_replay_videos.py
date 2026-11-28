#!/usr/bin/env python3
"""Render clearly labelled videos from real V015.2 run artifacts."""

from __future__ import annotations

import csv
import json
import os
from pathlib import Path

import cv2
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


ROOT = Path(__file__).resolve().parents[1]
VIDEOS = ROOT / "videos"
FPS = 5.0


def writer(path, size=(1280, 720)):
    return cv2.VideoWriter(
        str(path), cv2.VideoWriter_fourcc(*"mp4v"), FPS, size
    )


def figure_frame(figure):
    figure.canvas.draw()
    image = np.asarray(figure.canvas.buffer_rgba())
    return cv2.cvtColor(image, cv2.COLOR_RGBA2BGR)


def label(image, lines):
    canvas = image.copy()
    overlay = canvas.copy()
    cv2.rectangle(overlay, (0, 0), (canvas.shape[1], 82), (18, 18, 18), -1)
    canvas = cv2.addWeighted(overlay, 0.82, canvas, 0.18, 0)
    for index, text in enumerate(lines):
        cv2.putText(
            canvas,
            text,
            (18, 28 + index * 28),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.72,
            (245, 245, 245),
            2,
            cv2.LINE_AA,
        )
    return canvas


def mapping_replay():
    result = json.loads(
        (ROOT / "runs/full_field_mapping/RESULT.json").read_text(
            encoding="utf-8"
        )
    )
    trajectories = result["trajectory_samples"]
    truth = np.asarray(
        [row["truth_position"][:2] for row in trajectories], dtype=float
    )
    estimate = np.asarray(
        [row["slam_position"][:2] for row in trajectories], dtype=float
    )
    output = VIDEOS / "V015_2_FULL_FIELD_MAPPING.mp4"
    stream = writer(output)
    frame_count = 40
    for frame in range(frame_count):
        count = max(2, int((frame + 1) * len(truth) / frame_count))
        fig, axis = plt.subplots(figsize=(12.8, 7.2), dpi=100)
        axis.plot(truth[:, 0], truth[:, 1], color="#bbbbbb", linewidth=1)
        axis.plot(estimate[:, 0], estimate[:, 1], color="#bbbbbb", linewidth=1)
        axis.plot(
            truth[:count, 0],
            truth[:count, 1],
            color="#1f77b4",
            linewidth=2,
            label="PhysX Ground Truth",
        )
        axis.plot(
            estimate[:count, 0],
            estimate[:count, 1],
            color="#d62728",
            linewidth=1.6,
            label="SLAM estimate",
        )
        axis.set_aspect("equal")
        axis.grid(True, alpha=0.25)
        axis.legend(loc="best")
        axis.set_xlabel("x (m)")
        axis.set_ylabel("y (m)")
        axis.set_title("V015.2 full-field route - real run data replay")
        trajectory_frame = figure_frame(fig)
        plt.close(fig)
        stream.write(
            label(
                cv2.resize(trajectory_frame, (1280, 720)),
                [
                    "REAL DATA REPLAY - not real-time GUI capture",
                    f"truth path {result.get('truth_path_m', 0):.3f} m; "
                    f"ATE {result.get('ate_rmse_m', 0):.4f} m",
                    f"frame {frame + 1}/{frame_count}",
                ],
            )
        )
    stream.release()


def pose_occupancy_replay():
    pose = json.loads(
        (ROOT / "maps/pose_graph/optimized_keyframes.json").read_text(
            encoding="utf-8"
        )
    )
    poses = np.asarray(pose["poses"], dtype=float)
    graph_image = cv2.imread(
        str(ROOT / "runs/pose_graph/POSE_GRAPH_BEFORE_AFTER.png")
    )
    occupancy = cv2.imread(
        str(ROOT / "maps/rmul2027_3v3_v015_3/map.pgm"),
        cv2.IMREAD_GRAYSCALE,
    )
    occupancy_color = cv2.cvtColor(occupancy, cv2.COLOR_GRAY2BGR)
    output = VIDEOS / "V015_2_POSE_GRAPH_AND_OCCUPANCY.mp4"
    stream = writer(output)
    frame_count = 30
    for frame in range(frame_count):
        count = max(2, int((frame + 1) * len(poses) / frame_count))
        fig, axis = plt.subplots(figsize=(6.4, 7.2), dpi=100)
        axis.plot(poses[:, 0], poses[:, 1], color="#cccccc", linewidth=1)
        axis.scatter(
            poses[:count, 0], poses[:count, 1], c="#d62728", s=8
        )
        axis.set_aspect("equal")
        axis.grid(True, alpha=0.25)
        axis.set_title("Optimized historical keyframes")
        pose_frame = figure_frame(fig)
        plt.close(fig)
        left = cv2.resize(pose_frame, (640, 720))
        right = cv2.resize(occupancy_color, (640, 720))
        canvas = np.hstack((left, right))
        stream.write(
            label(
                canvas,
                [
                    "REAL MAP/POSE DATA REPLAY",
                    "left: pose graph; right: saved probability occupancy",
                    f"keyframes {count}/{len(poses)}",
                ],
            )
        )
    stream.release()


def occlusion_replay():
    measurement = ROOT / "runs/occlusion/measurement"
    raw = np.load(measurement / "colored_xyz.npy")
    visible = np.load(measurement / "visible_xyz.npy")
    transform = np.load(measurement / "camera_from_lidar.npy")
    camera = raw @ transform[:3, :3].T + transform[:3, 3]
    payload = json.loads(
        (measurement / "RESULT.json").read_text(encoding="utf-8")
    )
    k = np.asarray(payload["camera_info"]["k"], dtype=float).reshape(3, 3)
    front = camera[:, 2] > 0.05
    u = k[0, 0] * camera[front, 0] / camera[front, 2] + k[0, 2]
    v = k[1, 1] * camera[front, 1] / camera[front, 2] + k[1, 2]
    points = camera[front]
    inside = (
        (u >= 0)
        & (u < 1440)
        & (v >= 0)
        & (v < 1080)
    )
    points = points[inside]
    u = u[inside]
    v = v[inside]
    output = VIDEOS / "V015_2_PHYSICAL_OCCLUSION.mp4"
    stream = writer(output)
    frame_count = 30
    base = np.full((1080, 1440, 3), 245, dtype=np.uint8)
    for frame in range(frame_count):
        count = max(1, int((frame + 1) * len(points) / frame_count))
        canvas = base.copy()
        xu = np.clip(u[:count].astype(int), 0, 1439)
        yv = np.clip(v[:count].astype(int), 0, 1079)
        depths = points[:count, 2]
        colors = plt.get_cmap("turbo")(
            np.clip(
                (depths - np.min(depths))
                / max(np.ptp(depths), 1.0e-6),
                0,
                1,
            )
        )[:, :3][:, ::-1] * 255
        canvas[yv, xu] = colors.astype(np.uint8)
        canvas = cv2.resize(canvas, (1280, 720))
        stream.write(
            label(
                canvas,
                [
                    "REAL OCCLUSION DATA REPLAY",
                    "Camera-frame LiDAR points; depth-colored projection",
                    f"points {count}/{len(points)}",
                ],
            )
        )
    stream.release()


def robot_model_replay():
    before = (
        ROOT.parent / "S-ROS-FUSION-01-V015-1/runs/final/V015_1_RVIZ_SLAM.png"
    )
    after = ROOT / "runs/robot_model/render/V015_2_ROBOT_MODEL_ISO.png"
    lidar_plot = ROOT / "runs/lidar_geometry/POINTCLOUD_FRAME_COMPARISON.png"
    if not before.is_file() or not after.is_file() or not lidar_plot.is_file():
        return
    left = cv2.imread(str(before))
    right = cv2.imread(str(after))
    lidar = cv2.imread(str(lidar_plot))
    with (ROOT / "runs/robot_model/MODEL_VERIFY.json").open(
        encoding="utf-8"
    ) as stream:
        verify = json.load(stream)
    output = VIDEOS / "V015_2_ROBOT_MODEL_LIDAR_FIX.mp4"
    writer_object = writer(output)
    for index in range(40):
        moving = right.copy()
        angle = -30 + index * 3
        rows, cols = moving.shape[:2]
        matrix = cv2.getRotationMatrix2D(
            (cols / 2, rows / 2), angle, 1.0
        )
        moving = cv2.warpAffine(
            moving, matrix, (cols, rows), borderValue=(245, 245, 240)
        )
        before_panel = cv2.resize(left, (640, 720))
        after_panel = cv2.resize(
            moving if index < 20 else lidar,
            (640, 720),
        )
        canvas = np.hstack((before_panel, after_panel))
        writer_object.write(
            label(
                canvas,
                (
                    [
                        "LEFT: inherited V015.1 RViz failure | RIGHT: V015.2 model",
                        "Actual exported meshes rendered from live TF",
                        f"11 links, 10 joints; max bound error "
                        f"{max(row['high_bounds_max_error_m'] for row in verify['links'].values()):.2e} m",
                    ]
                    if index < 20
                    else [
                        "REAL LiDAR DATA REPLAY",
                        "Raw scans in mid360_link, base_link and odom",
                        "Rigid-transform distance preservation <= 1e-5 m",
                    ]
                ),
            )
        )
    writer_object.release()


def validate_outputs(paths):
    rows = []
    for path in paths:
        capture = cv2.VideoCapture(str(path))
        frame_count = int(capture.get(cv2.CAP_PROP_FRAME_COUNT))
        fps = float(capture.get(cv2.CAP_PROP_FPS))
        ok, frame = capture.read()
        nonblank = bool(ok and frame is not None and float(frame.std()) > 2.0)
        capture.release()
        rows.append(
            {
                "path": str(path),
                "exists": path.is_file(),
                "decodes": bool(ok),
                "frame_count": frame_count,
                "container_fps": fps,
                "nonblank": nonblank,
                "size_bytes": path.stat().st_size if path.is_file() else None,
            }
        )
    result = {
        "schema": "S-ROS-FUSION-01-V015-3-REPLAY-VIDEO-001",
        "status": (
            "V015_2_DATA_REPLAY_VIDEO_PASS"
            if all(row["exists"] and row["decodes"] and row["nonblank"] for row in rows)
            else "V015_2_DATA_REPLAY_VIDEO_FAIL"
        ),
        "source": "real run receipts, saved maps and measured point data",
        "videos": rows,
        "provenance": (
            "These are labelled data replays. They are not asserted to be "
            "real-time sensor or GUI recordings."
        ),
    }
    (ROOT / "runs/final/REPLAY_VIDEO_VALIDATION.json").write_text(
        json.dumps(result, indent=2) + "\n", encoding="utf-8"
    )
    print(json.dumps(result))


def main():
    VIDEOS.mkdir(parents=True, exist_ok=True)
    mapping_replay()
    pose_occupancy_replay()
    occlusion_replay()
    robot_model_replay()
    paths = [
        VIDEOS / "V015_2_FULL_FIELD_MAPPING.mp4",
        VIDEOS / "V015_2_POSE_GRAPH_AND_OCCUPANCY.mp4",
        VIDEOS / "V015_2_PHYSICAL_OCCLUSION.mp4",
        VIDEOS / "V015_2_ROBOT_MODEL_LIDAR_FIX.mp4",
    ]
    validate_outputs(paths)


if __name__ == "__main__":
    main()
