#!/usr/bin/env python3
"""Generate evidence plots from V014.1 machine-readable results."""

from __future__ import annotations

import json
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "runs/final/plots"


def load(path: Path):
    return json.loads(path.read_text(encoding="utf-8"))


def main() -> int:
    OUT.mkdir(parents=True, exist_ok=True)
    speed = load(ROOT / "runs/v014_1_speed/RESULT.json")
    plt.figure(figsize=(10, 6))
    for stage in speed["stages"]:
        times = np.asarray(
            [sample["relative_s"] for sample in stage["samples"]]
        )
        positions = np.asarray(
            [sample["position"][:2] for sample in stage["samples"]]
        )
        speeds = np.zeros(len(positions))
        for index in range(2, len(positions)):
            dt = times[index - 1] - times[index - 2]
            if dt > 1e-6:
                speeds[index] = (
                    np.linalg.norm(positions[index - 1] - positions[index - 2])
                    / dt
                )
        plt.plot(times, speeds, label=f"{stage['target_m_s']:.1f} m/s")
    plt.axhspan(0.45, 0.55, color="tab:green", alpha=0.12, label="0.5 band")
    plt.xlabel("Simulation time from start (s)")
    plt.ylabel("Ground-truth speed (m/s)")
    plt.title("V014.1 staged forward speed")
    plt.grid(True, alpha=0.3)
    plt.legend()
    plt.tight_layout()
    plt.savefig(OUT / "SPEED_CURVES.png", dpi=160)
    plt.close()

    stage = next(
        row for row in speed["stages"] if row["target_m_s"] == 0.5
    )
    times = np.asarray([row["relative_s"] for row in stage["samples"]])
    fig, axes = plt.subplots(2, 1, figsize=(11, 8), sharex=True)
    for side in ("fl", "fr", "rl", "rr"):
        axes[0].plot(
            times,
            [
                row["wheel_velocity"][f"wheel_{side}_joint"]
                for row in stage["samples"]
            ],
            label=side,
        )
        axes[1].plot(
            times,
            [
                row["steer_position"][f"steer_{side}_joint"]
                for row in stage["samples"]
            ],
            label=side,
        )
    axes[0].set_ylabel("wheel joint rate (rad/s)")
    axes[0].set_title("V014.1 0.5 m/s wheel and steering response")
    axes[1].set_ylabel("steering position (rad)")
    axes[1].set_xlabel("simulation time from measured start (s)")
    for axis in axes:
        axis.grid(True, alpha=0.3)
        axis.legend(ncol=4)
    plt.tight_layout()
    plt.savefig(OUT / "WHEEL_STEER_CURVES.png", dpi=160)
    plt.close()

    baseline = load(
        ROOT / "runs/v014_1_fusion/density_probe/same_pose_500.json"
    )
    optimized = load(
        ROOT / "runs/v014_1_fusion/density_probe/same_pose_10000.json"
    )
    labels = ["5 kHz baseline", "10 kHz selected"]
    points = [
        baseline["lidar_points"]["mean"],
        optimized["lidar_points"]["mean"],
    ]
    visible = [
        baseline["projection"]["mean_visible_points"],
        optimized["projection"]["mean_visible_points"],
    ]
    fig, axes = plt.subplots(1, 2, figsize=(11, 5))
    axes[0].bar(labels, points, color=["tab:gray", "tab:blue"])
    axes[0].set_title("Mean LiDAR points per frame")
    axes[0].set_ylabel("points")
    axes[1].bar(labels, visible, color=["tab:gray", "tab:orange"])
    axes[1].set_title("Mean points inside camera image")
    axes[1].set_ylabel("points")
    for axis in axes:
        axis.grid(True, axis="y", alpha=0.3)
        axis.tick_params(axis="x", rotation=10)
    plt.tight_layout()
    plt.savefig(OUT / "FUSION_COVERAGE_AB.png", dpi=160)
    plt.close()

    performance_path = ROOT / "runs/v014_1_fusion/PERFORMANCE_10K.json"
    if not performance_path.is_file():
        performance_path = ROOT / "runs/v014_1_fusion/PERFORMANCE.json"
    performance = load(performance_path)
    if (ROOT / "runs/v014_1_fusion/high_speed/RESULT.json").is_file():
        high = load(ROOT / "runs/v014_1_fusion/high_speed/RESULT.json")
        high_wall = high["rates"]
    else:
        high_wall = {}
    labels = ["camera", "lidar", "colored", "projection"]
    static_keys = [
        "camera",
        "lidar",
        "colored_points",
        "projection_image",
    ]
    static_rates = [
        performance["topic_rates_hz"][name] for name in static_keys
    ]
    plt.figure(figsize=(9, 5))
    x = np.arange(len(labels))
    plt.bar(x - 0.18, static_rates, width=0.36, label="static 30 s wall")
    if high_wall:
        moving_rates = [
            high_wall[name]["wall_hz"]
            for name in ("image", "lidar", "colored", "projection")
        ]
        plt.bar(x + 0.18, moving_rates, width=0.36, label="0.5 m/s wall")
    plt.axhline(5.0, color="tab:red", linestyle="--", label="5 Hz target")
    plt.xticks(x, labels)
    plt.ylabel("wall-clock Hz")
    plt.title("V014.1 sensor and fusion throughput")
    plt.grid(True, axis="y", alpha=0.3)
    plt.legend()
    plt.tight_layout()
    plt.savefig(OUT / "FUSION_RATES.png", dpi=160)
    plt.close()
    print(OUT)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
