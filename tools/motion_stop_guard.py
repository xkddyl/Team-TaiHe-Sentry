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
    maximum_sample_gap_s: float = 0.50,
    minimum_hold_s: float = 0.4,
    evaluation_wall_time_s: float | None = None,
) -> dict[str, Any]:
    def failure(reason, **details):
        return {
            "status": "FAIL",
            "reason": reason,
            "confirmed_hold_s": 0.0,
            **details,
        }

    limits = (
        maximum_speed_m_s,
        maximum_wheel_target_rad_s,
        maximum_wheel_actual_rad_s,
        maximum_evidence_age_s,
        maximum_sample_gap_s,
        minimum_hold_s,
    )
    if not all(
        math.isfinite(float(value)) and float(value) >= 0.0
        for value in limits
    ):
        return failure("INVALID_STOP_THRESHOLDS")
    if not isinstance(samples, list) or not samples:
        return {
            "status": "FAIL",
            "reason": "NO_STOP_EVIDENCE",
            "confirmed_hold_s": 0.0,
        }
    required_wheels = {"fl", "fr", "rl", "rr"}
    allowed_states = {
        "COMMANDED_STOP",
        "COMMAND_TIMEOUT_STOPPED",
        "EMERGENCY_STOPPED",
        "STOPPED",
    }
    required_fields = {
        "sim_time_s",
        "wheel_targets",
        "wheel_actual_rad_s",
        "planar_speed_m_s",
        "physx_planar_speed_m_s",
        "state",
        "control_status_age_s",
        "physx_age_s",
    }
    numeric_fields = (
        "sim_time_s",
        "planar_speed_m_s",
        "physx_planar_speed_m_s",
        "control_status_age_s",
        "physx_age_s",
    )
    previous_time = None
    observed_gap_s = 0.0
    for row in samples:
        if not isinstance(row, dict) or not required_fields <= set(row):
            return failure("INCOMPLETE_STOP_EVIDENCE")
        try:
            numeric_values = {
                field: float(row[field]) for field in numeric_fields
            }
        except (TypeError, ValueError):
            return failure("INVALID_STOP_EVIDENCE")
        current = numeric_values["sim_time_s"]
        targets = row["wheel_targets"]
        actual = row["wheel_actual_rad_s"]
        if (
            not isinstance(targets, dict)
            or set(targets) != required_wheels
            or not isinstance(actual, dict)
            or set(actual) != required_wheels
        ):
            return failure("INCOMPLETE_FOUR_WHEEL_EVIDENCE")
        try:
            wheel_values = [
                float(value)
                for value in (
                    *targets.values(),
                    *actual.values(),
                )
            ]
        except (TypeError, ValueError):
            return failure("INVALID_STOP_EVIDENCE")
        if not all(
            math.isfinite(value)
            for value in (*numeric_values.values(), *wheel_values)
        ):
            return failure("NONFINITE_STOP_EVIDENCE")
        # These fields are magnitudes and elapsed ages, never signed velocity.
        # A future-dated source or invalid magnitude cannot prove stopping.
        if any(numeric_values[field] < 0.0 for field in numeric_fields
               if field != "sim_time_s"):
            return failure("NEGATIVE_STOP_EVIDENCE")
        if previous_time is not None and current <= previous_time:
            return failure("NON_MONOTONIC_SIM_TIME")
        if previous_time is not None:
            observed_gap_s = max(observed_gap_s, current - previous_time)
        previous_time = current
        if row.get("state") not in allowed_states:
            return failure("CONTROL_NOT_IN_STOP_STATE")
        if numeric_values["control_status_age_s"] > maximum_evidence_age_s:
            return failure("CONTROL_STATUS_STALE")
        if numeric_values["physx_age_s"] > maximum_evidence_age_s:
            return failure("PHYSX_EVIDENCE_STALE")
    # Wall timestamps come from one monotonic clock domain. Never sort gaps away.
    wall_times = []
    if any("wall_time_s" in row for row in samples):
        try:
            wall_times = [float(row["wall_time_s"]) for row in samples]
        except (KeyError, TypeError, ValueError):
            return failure("INCOMPLETE_WALL_EVIDENCE")
        if not all(math.isfinite(value) for value in wall_times):
            return failure("NONFINITE_WALL_EVIDENCE")
        gaps = [right - left for left, right in zip(wall_times, wall_times[1:])]
        if any(gap <= 0.0 for gap in gaps):
            return failure("NON_MONOTONIC_WALL_TIME")
        if any(gap > maximum_sample_gap_s + 1.0e-9 for gap in gaps):
            return failure("WALL_EVIDENCE_GAP")
    if evaluation_wall_time_s is not None:
        if not wall_times:
            return failure("MISSING_WALL_EVIDENCE")
        age = float(evaluation_wall_time_s) - wall_times[-1]
        if not math.isfinite(age) or age < 0.0 or age > maximum_evidence_age_s:
            return failure("FINAL_WALL_EVIDENCE_STALE")
    tail_start = None
    for row in reversed(samples):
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
        return failure("STOP_NOT_OBSERVED")
    if observed_gap_s > float(maximum_sample_gap_s) + 1.0e-9:
        return failure(
            "STOP_EVIDENCE_GAP",
            maximum_sample_gap_s=float(maximum_sample_gap_s),
            observed_gap_s=float(observed_gap_s),
        )
    hold_s = float(samples[-1]["sim_time_s"]) - tail_start
    if hold_s >= minimum_hold_s and (not wall_times or evaluation_wall_time_s is None):
        return failure("WALL_FRESHNESS_NOT_VERIFIED")
    return {
        "status": "PASS" if hold_s >= minimum_hold_s else "FAIL",
        "reason": (
            "STOP_CONFIRMED"
            if hold_s >= minimum_hold_s
            else "STOP_HOLD_TOO_SHORT"
        ),
        "confirmed_hold_s": hold_s,
        "final_truth_planar_speed_m_s": float(
            samples[-1]["planar_speed_m_s"]
        ),
        "final_physx_planar_speed_m_s": float(
            samples[-1]["physx_planar_speed_m_s"]
        ),
        "final_wheel_actual_rad_s": samples[-1]["wheel_actual_rad_s"],
        "final_wheel_targets": samples[-1]["wheel_targets"],
        "samples": len(samples),
        "maximum_sample_gap_s": float(maximum_sample_gap_s),
    }
