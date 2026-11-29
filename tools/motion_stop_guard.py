"""Pure stop-confirmation checks for measured motion evidence."""

from __future__ import annotations

from typing import Any


def evaluate_stop_evidence(
    samples: list[dict[str, Any]],
    maximum_speed_m_s: float = 0.05,
    maximum_wheel_target_rad_s: float = 1.0e-3,
    minimum_hold_s: float = 0.4,
) -> dict[str, Any]:
    if not samples:
        return {
            "status": "FAIL",
            "reason": "NO_STOP_EVIDENCE",
            "confirmed_hold_s": 0.0,
        }
    ordered = sorted(samples, key=lambda row: float(row["sim_time_s"]))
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
        if not isinstance(targets, dict) or len(targets) != 4:
            return {
                "status": "FAIL",
                "reason": "INCOMPLETE_FOUR_WHEEL_EVIDENCE",
                "confirmed_hold_s": 0.0,
            }
    tail_start = None
    for row in reversed(ordered):
        targets = [
            float(value) for value in row["wheel_targets"].values()
        ]
        stopped = (
            float(row["planar_speed_m_s"]) <= maximum_speed_m_s
            and all(
                abs(value) <= maximum_wheel_target_rad_s
                for value in targets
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
        "final_planar_speed_m_s": float(
            ordered[-1]["planar_speed_m_s"]
        ),
        "final_wheel_targets": ordered[-1]["wheel_targets"],
        "samples": len(ordered),
    }
