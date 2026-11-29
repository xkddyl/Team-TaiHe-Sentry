"""Pure stop-confirmation checks for measured motion evidence."""

from __future__ import annotations

import math
from typing import Any


def evaluate_stop_evidence(
    samples: list[dict[str, Any]],
    maximum_speed_m_s: float = 0.05,
    maximum_wheel_target_rad_s: float = 1.0e-3,
    maximum_wheel_actual_rad_s: float = 0.10,
    maximum_evidence_age_s: float = 0.50,
    minimum_hold_s: float = 0.4,
) -> dict[str, Any]:
    if not samples:
        return {
            "status": "FAIL",
            "reason": "NO_STOP_EVIDENCE",
            "confirmed_hold_s": 0.0,
        }
    ordered = sorted(samples, key=lambda row: float(row["sim_time_s"]))
    required_wheels = {"fl", "fr", "rl", "rr"}
    allowed_states = {
        "COMMANDED_STOP",
        "COMMAND_TIMEOUT_STOPPED",
        "EMERGENCY_STOPPED",
        "STOPPED",
    }
    previous_time = None
    for row in ordered:
        current = float(row["sim_time_s"])
        if previous_time is not None and current <= previous_time:
            return {
                "status": "FAIL",
                "reason": "NON_MONOTONIC_SIM_TIME",
                "confirmed_hold_s": 0.0,
            }
        previous_time = current
        targets = row.get("wheel_targets")
        actual = row.get("wheel_actual_rad_s")
        if (
            not isinstance(targets, dict)
            or set(targets) != required_wheels
            or not isinstance(actual, dict)
            or set(actual) != required_wheels
        ):
            return {
                "status": "FAIL",
                "reason": "INCOMPLETE_FOUR_WHEEL_EVIDENCE",
                "confirmed_hold_s": 0.0,
            }
        if row.get("state") not in allowed_states:
            return {
                "status": "FAIL",
                "reason": "CONTROL_NOT_IN_STOP_STATE",
                "confirmed_hold_s": 0.0,
            }
        if (
            not math.isfinite(float(row.get("control_status_age_s", math.inf)))
            or float(row["control_status_age_s"]) > maximum_evidence_age_s
        ):
            return {
                "status": "FAIL",
                "reason": "CONTROL_STATUS_STALE",
                "confirmed_hold_s": 0.0,
            }
        if (
            not math.isfinite(float(row.get("physx_age_s", math.inf)))
            or float(row["physx_age_s"]) > maximum_evidence_age_s
        ):
            return {
                "status": "FAIL",
                "reason": "PHYSX_EVIDENCE_STALE",
                "confirmed_hold_s": 0.0,
            }
    tail_start = None
    for row in reversed(ordered):
        targets = [
            float(value) for value in row["wheel_targets"].values()
        ]
        actual = [float(value) for value in row["wheel_actual_rad_s"].values()]
        truth_speed = float(row["planar_speed_m_s"])
        physx_speed = float(row["physx_planar_speed_m_s"])
        effective_speed = max(truth_speed, physx_speed)
        stopped = (
            effective_speed <= maximum_speed_m_s
            and all(
                abs(value) <= maximum_wheel_target_rad_s
                for value in targets
            )
            and all(
                abs(value) <= maximum_wheel_actual_rad_s for value in actual
            )
        )
        if not stopped:
            break
        tail_start = float(row["sim_time_s"])
    if tail_start is None:
        return {
            "status": "FAIL",
            "reason": "STOP_NOT_OBSERVED",
            "confirmed_hold_s": 0.0,
        }
    hold_s = float(ordered[-1]["sim_time_s"]) - tail_start
    return {
        "status": "PASS" if hold_s >= minimum_hold_s else "FAIL",
        "reason": (
            "STOP_CONFIRMED"
            if hold_s >= minimum_hold_s
            else "STOP_HOLD_TOO_SHORT"
        ),
        "confirmed_hold_s": hold_s,
        "final_truth_planar_speed_m_s": float(
            ordered[-1]["planar_speed_m_s"]
        ),
        "final_physx_planar_speed_m_s": float(
            ordered[-1]["physx_planar_speed_m_s"]
        ),
        "final_wheel_actual_rad_s": ordered[-1]["wheel_actual_rad_s"],
        "final_wheel_targets": ordered[-1]["wheel_targets"],
        "samples": len(ordered),
    }
