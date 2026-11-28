#!/usr/bin/env python3
"""Aggregate A/B/C/D/E runtime comparisons into CSV, PNG and JSON."""

from __future__ import annotations

import csv
import json
from datetime import datetime, timezone
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt


ROOT = Path(__file__).resolve().parents[1]
INPUT = ROOT / "runs/headless_performance"
OUT = ROOT / "evaluation"

LABELS = (
    ("A_gui_rviz_slam_fusion", "gui_inspection_final.json"),
    ("B_headless_slam", "headless_mapping_final.json"),
    ("C_headless_slam_fusion", "headless_fusion_final2.json"),
    ("D_headless_fusion_monitor", "headless_fusion_monitor_final2.json"),
    ("E_headless_recording", "headless_recording_final.json"),
)


def load(path):
    return json.loads(path.read_text(encoding="utf-8")) if path.is_file() else {}


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    rows = []
    for label, filename in LABELS:
        data = load(INPUT / filename)
        rates = data.get("wall_rates_hz", {})
        rows.append(
            {
                "case": label,
                "status": "MEASURED" if data else "NOT_TESTED",
                "duration_s": data.get("duration_s"),
                "gpu_avg_pct": (data.get("gpu_utilization_pct") or {}).get(
                    "mean"
                ),
                "gpu_peak_pct": (data.get("gpu_utilization_pct") or {}).get(
                    "peak"
                ),
                "gpu_mem_avg_mib": (data.get("gpu_memory_mib") or {}).get(
                    "mean"
                ),
                "gpu_mem_peak_mib": (data.get("gpu_memory_mib") or {}).get(
                    "peak"
                ),
                "cpu_avg_pct": (data.get("system_cpu_pct") or {}).get(
                    "mean"
                ),
                "ram_avg_pct": (data.get("system_ram_pct") or {}).get(
                    "mean"
                ),
                "isaac_rss_avg_mib": (data.get("isaac_rss_mib") or {}).get(
                    "mean"
                ),
                "ros_rss_avg_mib": (data.get("ros_rss_mib") or {}).get(
                    "mean"
                ),
                "rtf": (
                    data["rtf"].get("mean")
                    if isinstance(data.get("rtf"), dict)
                    else data.get("rtf")
                ),
                "camera_hz": rates.get("camera"),
                "lidar_hz": rates.get("lidar"),
                "imu_hz": rates.get("imu"),
                "joint_hz": rates.get("joint"),
                "odom_hz": rates.get("odom"),
                "slam_hz": rates.get("slam_odom"),
                "fusion_hz": rates.get("fusion"),
                "latency_p50_ms": data.get("fusion_processing_ms_p50"),
                "latency_p95_ms": data.get("fusion_processing_ms_p95"),
                "latency_p99_ms": data.get("fusion_processing_ms_p99"),
                "disk_write_mib_s": data.get("disk_write_mib_s"),
                "ros_memory_growth_mib": data.get("memory_growth_mib"),
            }
        )
    csv_path = OUT / "headless_performance.csv"
    with csv_path.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)

    measured = [row for row in rows if row["status"] == "MEASURED"]
    fig, axes = plt.subplots(2, 2, figsize=(12, 8))
    labels = [row["case"].split("_", 1)[0] for row in measured]
    axes[0, 0].bar(
        labels,
        [row["gpu_avg_pct"] or 0.0 for row in measured],
        color="#3b82f6",
    )
    axes[0, 0].set_title("GPU average utilization (%)")
    axes[0, 1].bar(
        labels,
        [row["camera_hz"] or 0.0 for row in measured],
        color="#10b981",
        label="camera",
    )
    axes[0, 1].bar(
        labels,
        [row["fusion_hz"] or 0.0 for row in measured],
        bottom=[row["camera_hz"] or 0.0 for row in measured],
        color="#f59e0b",
        label="fusion",
    )
    axes[0, 1].set_title("Camera and fusion wall-clock rate (Hz)")
    axes[0, 1].legend()
    axes[1, 0].bar(
        labels,
        [row["rtf"] or 0.0 for row in measured],
        color="#8b5cf6",
    )
    axes[1, 0].set_title("Real-time factor")
    axes[1, 1].bar(
        labels,
        [row["ros_rss_avg_mib"] or 0.0 for row in measured],
        color="#ef4444",
    )
    axes[1, 1].set_title("ROS process RSS (MiB)")
    for axis in axes.flat:
        axis.grid(axis="y", alpha=0.25)
    fig.tight_layout()
    fig.savefig(OUT / "headless_performance.png", dpi=160)
    plt.close(fig)

    result = {
        "schema": "S-ROS-FUSION-01-V015-3-HEADLESS-COMPARISON-001",
        "timestamp_utc": datetime.now(timezone.utc).isoformat(),
        "status": (
            "HEADLESS_PERFORMANCE_COMPARISON_PASS"
            if all(row["status"] == "MEASURED" for row in rows)
            else "HEADLESS_PERFORMANCE_COMPARISON_PARTIAL"
        ),
        "rows": rows,
        "csv": str(csv_path),
        "plot": str(OUT / "headless_performance.png"),
        "note": (
            "All rates are wall-clock message rates. Container FPS is not used "
            "as a sensor rate. Missing cases remain NOT_TESTED."
        ),
    }
    (ROOT / "runs/headless_performance/RESULT.json").write_text(
        json.dumps(result, indent=2) + "\n", encoding="utf-8"
    )
    print(json.dumps(result))
    if result["status"].endswith("PARTIAL"):
        raise SystemExit(2)


if __name__ == "__main__":
    main()
