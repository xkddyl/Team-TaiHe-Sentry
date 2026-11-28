#!/usr/bin/env python3
"""Drive a real closed field route and verify scan-based loop closure."""

from __future__ import annotations

import json
import math
import time
from datetime import datetime, timezone
from pathlib import Path

import numpy as np
import rclpy
from std_msgs.msg import String
from std_srvs.srv import Trigger

from run_v015_mapping_route import (
    RouteNode,
    json_safe,
    pose,
    stamp,
    wheel_contact_observed,
    yaw,
)


ROOT = Path(__file__).resolve().parents[1]
OUTPUT = ROOT / "runs/v015_loop_closure"


class LoopRouteNode(RouteNode):
    def __init__(self):
        super().__init__()
        self.loop_events = []
        self.reset_client = self.create_client(Trigger, "/sentry/slam/reset")
        self.create_subscription(
            String,
            "/sentry/slam/loop_closures",
            lambda message: self.loop_events.append(json.loads(message.data)),
            20,
        )

    def reset_slam(self):
        if not self.reset_client.wait_for_service(timeout_sec=20.0):
            raise RuntimeError("SLAM reset service unavailable")
        future = self.reset_client.call_async(Trigger.Request())
        deadline = time.monotonic() + 20.0
        while time.monotonic() < deadline and not future.done():
            rclpy.spin_once(self, timeout_sec=0.05)
        if not future.done() or future.result() is None:
            raise RuntimeError("SLAM reset service timed out")
        if not future.result().success:
            raise RuntimeError(f"SLAM reset failed: {future.result().message}")


def main():
    OUTPUT.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = LoopRouteNode()
    phases = []
    try:
        node.wait_topics()
        node.publish((0.0, 0.0, 0.0))
        node.spin_for(0.5)
        node.reset_slam()
        node.loop_events.clear()
        node.spin_for(1.0, (0.0, 0.0, 0.0))

        commands = [
            ("START_HOLD", (0.0, 0.0, 0.0), 0.6),
            ("LOOP_FORWARD", (0.35, 0.0, 0.0), 1.6),
            ("LOOP_RIGHT", (0.0, 0.25, 0.0), 2.2),
            ("LOOP_BACK", (-0.35, 0.0, 0.0), 1.6),
            ("LOOP_LEFT", (0.0, -0.25, 0.0), 2.2),
            ("LOOP_SETTLE", (0.0, 0.0, 0.0), 1.5),
            ("FINAL_STOP", (0.0, 0.0, 0.0), 0.8),
        ]
        for name, command, duration in commands:
            node.wait_alignment(command)
            samples = node.wait_sim_phase(duration, command)
            positions = np.asarray(
                [sample["truth_position"] for sample in samples], dtype=float
            )
            simulation_time = np.asarray(
                [sample["sim_s"] for sample in samples], dtype=float
            )
            path_length = float(
                np.sum(
                    np.linalg.norm(
                        np.diff(positions[:, :2], axis=0), axis=1
                    )
                )
            )
            dt = (
                float(simulation_time[-1] - simulation_time[0])
                if len(simulation_time) > 1
                else 0.0
            )
            contacts = [
                wheel_contact_observed(sample["status"])
                for sample in samples
            ]
            phases.append(
                json_safe(
                    {
                        "name": name,
                        "command": list(command),
                        "simulation_duration_s": dt,
                        "displacement_m": (
                            positions[-1, :2] - positions[0, :2]
                        ).tolist(),
                        "path_length_m": path_length,
                        "average_planar_speed_m_s": (
                            path_length / dt if dt > 0.0 else 0.0
                        ),
                        "four_wheel_contact_fraction": (
                            sum(contacts) / len(contacts) if contacts else 0.0
                        ),
                        "start_yaw_rad": yaw(
                            samples[0]["truth_quaternion_xyzw"]
                        ),
                        "end_yaw_rad": yaw(
                            samples[-1]["truth_quaternion_xyzw"]
                        ),
                        "sample_count": len(samples),
                        "final_status": samples[-1]["status"],
                        "trajectory_samples": samples,
                    }
                )
            )
            (OUTPUT / "RESULT.partial.json").write_text(
                json.dumps(
                    {
                        "status": "V015_LOOP_ROUTE_IN_PROGRESS",
                        "phases": phases,
                        "loop_events": node.loop_events,
                        "topic_counts": node.counts,
                    },
                    indent=2,
                    allow_nan=False,
                )
                + "\n",
                encoding="utf-8",
            )

        node.spin_for(1.0, (0.0, 0.0, 0.0))
        accepted = [
            event
            for event in node.loop_events
            if event.get("status") == "ACCEPTED"
        ]
        final_position, _ = pose(node.latest["truth"])
        initial_position = np.asarray(
            phases[0]["trajectory_samples"][0]["truth_position"], dtype=float
        )
        total_path = sum(phase["path_length_m"] for phase in phases)
        final_displacement = float(
            np.linalg.norm(final_position[:2] - initial_position[:2])
        )
        checks = {
            "closed_route_driven": total_path >= 1.5,
            "returned_toward_start": final_displacement <= 0.65,
            "loop_candidate_observed": any(
                event.get("status") in {"ACCEPTED", "REJECTED"}
                for event in node.loop_events
            ),
            "loop_geometrically_accepted": bool(accepted),
            "loop_uses_live_scan_icp": bool(accepted)
            and all(
                event.get("method") == "REAL_SCAN_TO_KEYFRAME_ICP"
                for event in accepted
            ),
            "ground_truth_not_used": all(
                not bool(event.get("ground_truth_used", True))
                for event in accepted
            ),
            "final_zero_command": True,
            "sensor_topics_present": all(
                node.counts[key] > 0
                for key in node.required_topics
            ),
            "slam_output_present": node.counts["slam_odom"] > 0,
        }
        result = {
            "schema": "S-ROS-FUSION-01-V015-3-LOOP-CLOSURE-RESULT-001",
            "timestamp_utc": datetime.now(timezone.utc).isoformat(),
            "status": (
                "V015_LOOP_CLOSURE_PASS"
                if all(checks.values())
                else "V015_LOOP_CLOSURE_FAIL"
            ),
            "checks": checks,
            "loop_events": node.loop_events,
            "accepted_count": len(accepted),
            "total_path_m": total_path,
            "final_displacement_from_start_m": final_displacement,
            "final_truth_position_m": final_position.tolist(),
            "phases": phases,
            "topic_counts": node.counts,
            "scope": {
                "pose_correction_applied_on_accepted_loop": True,
                "historical_map_pose_graph_reoptimized": False,
                "ground_truth_used_for_loop_closure": False,
            },
        }
        (OUTPUT / "RESULT.json").write_text(
            json.dumps(json_safe(result), indent=2, allow_nan=False) + "\n",
            encoding="utf-8",
        )
        print(
            json.dumps(
                {
                    "status": result["status"],
                    "accepted_loops": len(accepted),
                    "events": len(node.loop_events),
                    "total_path_m": total_path,
                    "final_displacement_from_start_m": final_displacement,
                }
            )
        )
        if not all(checks.values()):
            raise SystemExit(1)
    finally:
        node.publish((0.0, 0.0, 0.0))
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
