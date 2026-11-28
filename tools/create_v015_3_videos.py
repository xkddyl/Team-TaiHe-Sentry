#!/usr/bin/env python3
"""Create labelled V015.3 data-replay videos from actual run evidence."""

from __future__ import annotations

import json
from pathlib import Path

import cv2
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


ROOT = Path(__file__).resolve().parents[1]
VIDEOS = ROOT / "videos"
FPS = 5.0


def writer(path):
    return cv2.VideoWriter(
        str(path),
        cv2.VideoWriter_fourcc(*"mp4v"),
        FPS,
        (1280, 720),
    )


def figure_frame(figure):
    figure.canvas.draw()
    rgba = np.asarray(figure.canvas.buffer_rgba())
    return cv2.cvtColor(rgba, cv2.COLOR_RGBA2BGR)


def label(image, lines):
    canvas = image.copy()
    overlay = canvas.copy()
    cv2.rectangle(
        overlay, (0, 0), (canvas.shape[1], 92), (16, 16, 16), -1
    )
    canvas = cv2.addWeighted(overlay, 0.82, canvas, 0.18, 0)
    for index, text in enumerate(lines):
        cv2.putText(
            canvas,
            text,
            (18, 28 + index * 28),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.7,
            (245, 245, 245),
            2,
            cv2.LINE_AA,
        )
    return canvas


def mapping_replay():
    result = json.loads(
        (
            ROOT / "runs/full_field_mapping/RESULT.json"
        ).read_text(encoding="utf-8")
    )
    rows = result["trajectory_samples"]
    truth = np.asarray(
        [row["truth_position"][:2] for row in rows], dtype=float
    )
    estimate = np.asarray(
        [row["slam_position"][:2] for row in rows], dtype=float
    )
    occupancy = cv2.imread(
        str(ROOT / "maps/rmul2027_3v3_v015_3/map.pgm"),
        cv2.IMREAD_GRAYSCALE,
    )
    occupancy = cv2.cvtColor(occupancy, cv2.COLOR_GRAY2BGR)
    output = VIDEOS / "V015_3_FULL_FIELD_MAPPING.mp4"
    stream = writer(output)
    for frame in range(60):
        count = max(2, int((frame + 1) * len(truth) / 60))
        figure, axis = plt.subplots(figsize=(6.4, 7.2), dpi=100)
        axis.plot(truth[:, 0], truth[:, 1], color="#bbbbbb")
        axis.plot(estimate[:, 0], estimate[:, 1], color="#bbbbbb")
        axis.plot(
            truth[:count, 0],
            truth[:count, 1],
            color="#1f77b4",
            linewidth=2,
            label="PhysX truth",
        )
        axis.plot(
            estimate[:count, 0],
            estimate[:count, 1],
            color="#d62728",
            linewidth=1.5,
            label="SLAM estimate",
        )
        axis.set_aspect("equal")
        axis.grid(True, alpha=0.25)
        axis.legend(loc="best")
        axis.set_title("Real V015.3 field route")
        trajectory = cv2.resize(figure_frame(figure), (640, 720))
        plt.close(figure)
        map_panel = cv2.resize(occupancy, (640, 720))
        stream.write(
            label(
                np.hstack((trajectory, map_panel)),
                [
                    "REAL DATA REPLAY - not a real-time GUI recording",
                    f"truth {result['truth_path_m']:.3f} m; ATE "
                    f"{result['ate_rmse_m']:.6f} m",
                    f"samples {count}/{len(truth)}",
                ],
            )
        )
    stream.release()
    return output


def pose_occupancy_replay():
    pose_result = json.loads(
        (
            ROOT / "runs/pose_graph_truth_eval/RESULT.json"
        ).read_text(encoding="utf-8")
    )
    plot = cv2.imread(
        str(ROOT / "runs/pose_graph_truth_eval/PRE_POST_GROUND_TRUTH.png")
    )
    occupancy = cv2.imread(
        str(ROOT / "maps/rmul2027_3v3_v015_3/map.pgm"),
        cv2.IMREAD_GRAYSCALE,
    )
    occupancy = cv2.cvtColor(occupancy, cv2.COLOR_GRAY2BGR)
    output = VIDEOS / "V015_3_POSE_GRAPH_AND_OCCUPANCY.mp4"
    stream = writer(output)
    for frame in range(30):
        alpha = min(1.0, (frame + 1) / 15.0)
        left = plot.copy()
        cv2.putText(
            left,
            f"pre/post GT evidence - reveal {alpha:.2f}",
            (20, left.shape[0] - 20),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.65,
            (20, 20, 20),
            2,
            cv2.LINE_AA,
        )
        canvas = np.hstack(
            (cv2.resize(left, (640, 720)), cv2.resize(occupancy, (640, 720)))
        )
        stream.write(
            label(
                canvas,
                [
                    "REAL POSE-GRAPH AND OCCUPANCY DATA REPLAY",
                    f"same {pose_result['keyframe_count']} keyframes on both sides",
                    "ground truth is evaluation-only",
                ],
            )
        )
    stream.release()
    return output


def occlusion_replay():
    measurement = ROOT / "runs/occlusion/measurement"
    points = np.load(measurement / "colored_xyz.npy")
    state = np.load(measurement / "visibility_state.npy")
    transform = np.load(measurement / "camera_from_lidar.npy")
    capture = json.loads(
        (measurement / "RESULT.json").read_text(encoding="utf-8")
    )
    result = json.loads(
        (ROOT / "runs/occlusion/RESULT.json").read_text(encoding="utf-8")
    )
    intrinsics = np.asarray(
        capture["camera_info"]["k"], dtype=float
    ).reshape(3, 3)
    camera = points @ transform[:3, :3].T + transform[:3, 3]
    front = camera[:, 2] > 0.05
    projected = np.full((len(points), 2), np.nan)
    projected[front, 0] = (
        intrinsics[0, 0] * camera[front, 0] / camera[front, 2]
        + intrinsics[0, 2]
    )
    projected[front, 1] = (
        intrinsics[1, 1] * camera[front, 1] / camera[front, 2]
        + intrinsics[1, 2]
    )
    inside = (
        front
        & np.isfinite(projected).all(axis=1)
        & (projected[:, 0] >= 0)
        & (projected[:, 0] < 1440)
        & (projected[:, 1] >= 0)
        & (projected[:, 1] < 1080)
    )
    indices = np.flatnonzero(inside)
    rtx = np.load(ROOT / "runs/occlusion/camera_rgb.npy")[..., :3]
    rtx = cv2.cvtColor(rtx, cv2.COLOR_RGB2BGR)
    raw = cv2.imread(str(measurement / "raw.png"))
    output = VIDEOS / "V015_3_PHYSICAL_OCCLUSION.mp4"
    stream = writer(output)
    for frame in range(40):
        count = max(1, int((frame + 1) * len(indices) / 40))
        selected = indices[:count]
        rtx_canvas = rtx.copy()
        raw_canvas = raw.copy()
        for index in selected:
            u = int(round(projected[index, 0]))
            v = int(round(projected[index, 1]))
            color = {
                0: (160, 160, 160),
                1: (0, 255, 0),
                2: (0, 0, 255),
            }[int(state[index])]
            cv2.circle(rtx_canvas, (u, v), 3, color, -1)
            cv2.circle(raw_canvas, (1439 - u, v), 3, color, -1)
        canvas = np.hstack(
            (
                cv2.resize(rtx_canvas, (640, 720)),
                cv2.resize(raw_canvas, (640, 720)),
            )
        )
        stream.write(
            label(
                canvas,
                [
                    "REAL OCCLUSION DATA REPLAY - green visible, red occluded",
                    f"precision {result['metrics']['precision']:.6f}; "
                    f"leakage {result['metrics']['occlusion_leakage_rate']:.6f}",
                    f"points {count}/{len(indices)}; UNKNOWN "
                    f"{result['metrics']['unknown_ratio']:.6f}",
                ],
            )
        )
    stream.release()
    return output


def robot_model_replay():
    before = (
        ROOT.parent
        / "S-ROS-FUSION-01-V015-2/runs/robot_model/render/V015_1_BEFORE_RVIZ.png"
    )
    after = (
        ROOT.parent
        / "S-ROS-FUSION-01-V015-2/runs/robot_model/render/V015_2_ROBOT_MODEL_ISO.png"
    )
    lidar = (
        ROOT.parent
        / "S-ROS-FUSION-01-V015-2/runs/lidar_geometry/POINTCLOUD_FRAME_COMPARISON.png"
    )
    output = VIDEOS / "V015_3_ROBOT_MODEL_LIDAR_FIX.mp4"
    left = cv2.resize(cv2.imread(str(before)), (640, 720))
    right_model = cv2.resize(cv2.imread(str(after)), (640, 720))
    lidar_image = cv2.resize(cv2.imread(str(lidar)), (640, 720))
    stream = writer(output)
    for frame in range(40):
        right = right_model if frame < 20 else lidar_image
        stream.write(
            label(
                np.hstack((left, right)),
                [
                    "INHERITED V015.2 MODEL/LIDAR EVIDENCE",
                    "left: pre-fix visual; right: actual mesh or raw LiDAR",
                    "11 bodies and 10 active DOF retained",
                ],
            )
        )
    stream.release()
    return output


def main():
    VIDEOS.mkdir(parents=True, exist_ok=True)
    outputs = [
        robot_model_replay(),
        mapping_replay(),
        pose_occupancy_replay(),
        occlusion_replay(),
    ]
    rows = []
    for path in outputs:
        capture = cv2.VideoCapture(str(path))
        frames = int(capture.get(cv2.CAP_PROP_FRAME_COUNT))
        fps = float(capture.get(cv2.CAP_PROP_FPS))
        ok, frame = capture.read()
        capture.release()
        rows.append(
            {
                "path": str(path),
                "decodes": bool(ok and frame is not None),
                "frame_count": frames,
                "container_fps": fps,
                "nonblank_std": float(frame.std()) if ok else 0.0,
                "size_bytes": path.stat().st_size,
            }
        )
    result = {
        "schema": "S-ROS-FUSION-01-V015-3-REPLAY-VIDEO-VALIDATION-001",
        "status": (
            "V015_3_REPLAY_VIDEOS_PASS"
            if all(
                row["decodes"]
                and row["frame_count"] > 0
                and row["nonblank_std"] > 2.0
                for row in rows
            )
            else "V015_3_REPLAY_VIDEOS_FAIL"
        ),
        "provenance": (
            "Actual V015.3 run receipts and measured sensor products. Videos "
            "are explicitly labelled data replays, not real-time GUI capture."
        ),
        "videos": rows,
    }
    (ROOT / "runs/final/REPLAY_VIDEO_VALIDATION.json").write_text(
        json.dumps(result, indent=2) + "\n", encoding="utf-8"
    )
    print(json.dumps(result))


if __name__ == "__main__":
    main()
