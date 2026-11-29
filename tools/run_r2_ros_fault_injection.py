#!/usr/bin/env python3
"""Offline ROS-message fault injection for R2 safety validation."""

from __future__ import annotations

import argparse
import json
import os
from datetime import datetime, timezone
from pathlib import Path

from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import String

from motion_stop_guard import evaluate_stop_evidence
from ros_message_evidence import build_stop_sample
from safety_state_machine import (
    SafetyLimits,
    SafetyObservation,
    SafetyStateMachine,
)


ROOT = Path(__file__).resolve().parents[1]
DEFAULT_OUTPUT = (
    ROOT
    / "runs/ros_fault_injection"
    / (
        datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
        + f"-{os.getpid()}.json"
    )
)
LIMITS = SafetyLimits(
    min_x_m=3.5,
    max_x_m=5.8,
    min_y_m=-3.5,
    max_y_m=0.5,
    command_timeout_s=0.25,
    maximum_planar_speed_m_s=0.65,
)


def stamp(message, value):
    message.header.stamp.sec = int(value)
    message.header.stamp.nanosec = int(round((value % 1.0) * 1e9))


def control_status(sim_s, state="COMMANDED_STOP"):
    return String(
        data=json.dumps(
            {
                "state": state,
                "simulation_time_s": sim_s,
                "wheel_target_rad_s": {
                    "fl": 0.0,
                    "fr": 0.0,
                    "rl": 0.0,
                    "rr": 0.0,
                },
                "wheel_actual_rad_s": {
                    "fl": 0.0,
                    "fr": 0.0,
                    "rl": 0.0,
                    "rr": 0.0,
                },
            }
        )
    )


def truth(sim_s):
    message = Odometry()
    stamp(message, sim_s)
    return message


def physx(sim_s):
    message = TwistStamped()
    stamp(message, sim_s)
    return message


def observation(
    sim_s,
    *,
    speed=0.0,
    command_age=0.0,
    communication=True,
    abnormal=False,
    control_age=0.0,
):
    return SafetyObservation(
        sim_time_s=sim_s,
        x_m=4.0,
        y_m=-1.0,
        planar_speed_m_s=speed,
        command_age_s=command_age,
        wheel_targets=(0.0, 0.0, 0.0, 0.0),
        communication_ok=communication,
        abnormal_exit=abnormal,
        control_status_age_s=control_age,
    )


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--output", type=Path, default=DEFAULT_OUTPUT)
    args = parser.parse_args()
    if args.output.exists():
        raise SystemExit(f"refusing to overwrite fault receipt: {args.output}")
    good = [
        build_stop_sample(truth(t), control_status(t), physx(t), t)
        for t in (1.0, 1.1, 1.6)
    ]
    stale_status = [
        build_stop_sample(truth(t), control_status(0.0), physx(t), t)
        for t in (1.0, 1.1, 1.6)
    ]
    stale_physx = [
        build_stop_sample(truth(t), control_status(t), physx(0.0), t)
        for t in (1.0, 1.1, 1.6)
    ]
    good_result = evaluate_stop_evidence(good)
    stale_status_result = evaluate_stop_evidence(stale_status)
    stale_physx_result = evaluate_stop_evidence(stale_physx)

    watchdog_machine = SafetyStateMachine(LIMITS)
    watchdog_machine.start()
    watchdog_result = watchdog_machine.watchdog(10.6, 10.0)
    timeout_machine = SafetyStateMachine(LIMITS)
    timeout_machine.start()
    timeout_result = timeout_machine.observe(
        observation(1.0, speed=0.3, command_age=0.3)
    )
    communication_machine = SafetyStateMachine(LIMITS)
    communication_machine.start()
    communication_result = communication_machine.observe(
        observation(1.0, communication=False)
    )
    exit_machine = SafetyStateMachine(LIMITS)
    exit_machine.start()
    exit_result = exit_machine.observe(observation(1.0, abnormal=True))
    status_machine = SafetyStateMachine(LIMITS)
    status_machine.start()
    status_result = status_machine.observe(
        observation(1.0, speed=0.3, control_age=0.6)
    )

    checks = {
        "good_stop_evidence_pass": good_result["status"] == "PASS",
        "stale_control_status_fails": (
            stale_status_result["reason"] == "CONTROL_STATUS_STALE"
        ),
        "stale_physx_fails": (
            stale_physx_result["reason"] == "PHYSX_EVIDENCE_STALE"
        ),
        "trajectory_silence_aborts": (
            watchdog_result.reason == "TRAJECTORY_STREAM_STALE"
            and watchdog_result.action == "PUBLISH_ZERO_AND_ABORT"
        ),
        "command_timeout_aborts": (
            timeout_result.reason == "COMMAND_TIMEOUT"
            and timeout_result.action == "PUBLISH_ZERO_AND_ABORT"
        ),
        "communication_loss_aborts": (
            communication_result.reason == "COMMUNICATION_FAILURE"
        ),
        "abnormal_exit_aborts": (
            exit_result.reason == "ABNORMAL_PROCESS_EXIT"
        ),
        "stale_control_status_aborts": (
            status_result.reason == "CONTROL_STATUS_STALE"
        ),
    }
    payload = {
        "schema": "TAIHE-SENTRY-V0154-R2-ROS-FAULT-INJECTION-001",
        "generated_at": datetime.now(timezone.utc).isoformat(),
        "status": "PASS" if all(checks.values()) else "FAIL",
        "scope": "Offline actual ROS message objects and DDS-independent safety logic; not physical stopping.",
        "checks": checks,
        "good_stop": good_result,
        "stale_control_status": stale_status_result,
        "stale_physx": stale_physx_result,
        "watchdog": watchdog_result.__dict__,
        "command_timeout": timeout_result.__dict__,
        "communication_failure": communication_result.__dict__,
        "abnormal_exit": exit_result.__dict__,
        "stale_control_state": status_result.__dict__,
    }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(payload, indent=2))
    raise SystemExit(0 if payload["status"] == "PASS" else 1)


if __name__ == "__main__":
    main()
