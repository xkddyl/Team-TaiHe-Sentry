"""Pure motion-safety decisions used by bounded test harnesses."""

from __future__ import annotations

from dataclasses import dataclass, field
import math
from typing import Any


@dataclass(frozen=True)
class SafetyLimits:
    min_x_m: float
    max_x_m: float
    min_y_m: float
    max_y_m: float
    command_timeout_s: float
    maximum_planar_speed_m_s: float
    maximum_control_status_age_s: float = 0.5
    maximum_observation_silence_s: float = 0.5
    maximum_sim_time_step_s: float = 0.5
    stopped_planar_speed_m_s: float = 0.05
    stopped_wheel_target_rad_s: float = 1.0e-3
    stop_hold_s: float = 0.4


@dataclass(frozen=True)
class SafetyObservation:
    sim_time_s: float
    x_m: float
    y_m: float
    planar_speed_m_s: float
    command_age_s: float
    wheel_targets: tuple[float, ...]
    communication_ok: bool = True
    abnormal_exit: bool = False
    stop_confirmation_available: bool = True
    control_status_age_s: float = 0.0


@dataclass
class Decision:
    state: str
    action: str
    reason: str


@dataclass
class SafetyStateMachine:
    limits: SafetyLimits
    state: str = "INITIALIZING"
    stop_candidate_since_s: float | None = None
    last_sim_time_s: float | None = None
    last_reason: str = "NOT_STARTED"
    transitions: list[dict[str, Any]] = field(default_factory=list)

    def _transition(
        self, state: str, action: str, reason: str, sim_time_s: float | None
    ) -> Decision:
        changed = state != self.state
        self.state = state
        self.last_reason = reason
        if changed:
            self.transitions.append(
                {
                    "sim_time_s": sim_time_s,
                    "state": state,
                    "action": action,
                    "reason": reason,
                }
            )
        return Decision(state, action, reason)

    def start(self) -> Decision:
        if self.state in {"RUNNING", "STOP_REQUESTED"}:
            return Decision(self.state, "NONE", "IDEMPOTENT_START")
        if self.state not in {"INITIALIZING", "STOPPED"}:
            return Decision(
                self.state,
                "NONE",
                "RESET_REQUIRED_AFTER_FAULT",
            )
        self.stop_candidate_since_s = None
        self.last_sim_time_s = None
        return self._transition("RUNNING", "NONE", "STARTED", None)

    def request_stop(self, sim_time_s: float | None = None) -> Decision:
        if self.state in {"STOP_REQUESTED", "STOPPED"}:
            return Decision(self.state, "PUBLISH_ZERO", "IDEMPOTENT_STOP")
        self.stop_candidate_since_s = None
        return self._transition(
            "STOP_REQUESTED",
            "PUBLISH_ZERO",
            "STOP_REQUESTED",
            sim_time_s,
        )

    def reset(self) -> Decision:
        self.stop_candidate_since_s = None
        self.last_sim_time_s = None
        return self._transition(
            "INITIALIZING", "NONE", "MANUAL_RESET", None
        )

    def observe(self, value: SafetyObservation) -> Decision:
        if self.state in {"INITIALIZING", "STOPPED"}:
            return Decision(self.state, "PUBLISH_ZERO", "NOT_RUNNING")
        numeric_values = (
            value.sim_time_s,
            value.x_m,
            value.y_m,
            value.planar_speed_m_s,
            value.command_age_s,
            value.control_status_age_s,
            *value.wheel_targets,
        )
        if not all(math.isfinite(float(item)) for item in numeric_values):
            return self._transition(
                "FAULT_STOP",
                "PUBLISH_ZERO_AND_ABORT",
                "NONFINITE_OBSERVATION",
                None,
            )
        if (
            self.last_sim_time_s is not None
            and value.sim_time_s - self.last_sim_time_s
            > self.limits.maximum_sim_time_step_s
        ):
            return self._transition(
                "FAULT_STOP",
                "PUBLISH_ZERO_AND_ABORT",
                "SIM_TIME_DISCONTINUITY",
                value.sim_time_s,
            )
        if (
            self.last_sim_time_s is not None
            and value.sim_time_s <= self.last_sim_time_s
        ):
            return self._transition(
                "FAULT_STOP",
                "PUBLISH_ZERO_AND_ABORT",
                "NON_ADVANCING_OR_DUPLICATE_SIM_TIME",
                value.sim_time_s,
            )
        self.last_sim_time_s = value.sim_time_s
        if not value.communication_ok:
            return self._transition(
                "FAULT_STOP",
                "PUBLISH_ZERO_AND_ABORT",
                "COMMUNICATION_FAILURE",
                value.sim_time_s,
            )
        if value.abnormal_exit:
            return self._transition(
                "FAULT_STOP",
                "PUBLISH_ZERO_AND_ABORT",
                "ABNORMAL_PROCESS_EXIT",
                value.sim_time_s,
            )
        if value.control_status_age_s > self.limits.maximum_control_status_age_s:
            return self._transition(
                "FAULT_STOP",
                "PUBLISH_ZERO_AND_ABORT",
                "CONTROL_STATUS_STALE",
                value.sim_time_s,
            )
        if not (
            self.limits.min_x_m <= value.x_m <= self.limits.max_x_m
            and self.limits.min_y_m <= value.y_m <= self.limits.max_y_m
        ):
            return self._transition(
                "FAULT_STOP",
                "PUBLISH_ZERO_AND_ABORT",
                "SAFETY_CORRIDOR_EXCEEDED",
                value.sim_time_s,
            )
        if value.planar_speed_m_s > self.limits.maximum_planar_speed_m_s:
            return self._transition(
                "FAULT_STOP",
                "PUBLISH_ZERO_AND_ABORT",
                "PLANAR_SPEED_LIMIT_EXCEEDED",
                value.sim_time_s,
            )
        if (
            self.state == "RUNNING"
            and value.command_age_s > self.limits.command_timeout_s
        ):
            self.stop_candidate_since_s = None
            return self._transition(
                "STOP_REQUESTED",
                "PUBLISH_ZERO_AND_ABORT",
                "COMMAND_TIMEOUT",
                value.sim_time_s,
            )
        if self.state != "STOP_REQUESTED":
            return Decision(self.state, "CONTINUE", "WITHIN_LIMITS")
        if not value.stop_confirmation_available:
            return self._transition(
                "STOP_CONFIRMATION_UNAVAILABLE",
                "TERMINATE_AND_REPORT_FAILURE",
                "NO_STOP_EVIDENCE",
                value.sim_time_s,
            )
        targets_zero = bool(value.wheel_targets) and all(
            abs(float(target)) <= self.limits.stopped_wheel_target_rad_s
            for target in value.wheel_targets
        )
        speed_stopped = (
            value.planar_speed_m_s
            <= self.limits.stopped_planar_speed_m_s
        )
        if not targets_zero or not speed_stopped:
            self.stop_candidate_since_s = None
            return Decision(
                "STOP_REQUESTED", "PUBLISH_ZERO", "STOPPING"
            )
        if self.stop_candidate_since_s is None:
            self.stop_candidate_since_s = value.sim_time_s
            return Decision(
                "STOP_REQUESTED", "PUBLISH_ZERO", "STOP_SETTLING"
            )
        held_s = value.sim_time_s - self.stop_candidate_since_s
        if held_s < self.limits.stop_hold_s:
            return Decision(
                "STOP_REQUESTED", "PUBLISH_ZERO", "STOP_SETTLING"
            )
        return self._transition(
            "STOPPED",
            "SAFE_TO_TERMINATE",
            "STOP_CONFIRMED",
            value.sim_time_s,
        )

    def watchdog(self, wall_now_s: float, last_observation_wall_s: float):
        if not (
            math.isfinite(float(wall_now_s))
            and math.isfinite(float(last_observation_wall_s))
        ):
            return self._transition(
                "FAULT_STOP",
                "PUBLISH_ZERO_AND_ABORT",
                "NONFINITE_WATCHDOG_TIME",
                None,
            )
        if self.state != "RUNNING":
            return Decision(self.state, "PUBLISH_ZERO", "WATCHDOG_NOT_RUNNING")
        silence_s = float(wall_now_s) - float(last_observation_wall_s)
        if silence_s <= self.limits.maximum_observation_silence_s:
            return Decision(self.state, "CONTINUE", "OBSERVATION_FRESH")
        return self._transition(
            "FAULT_STOP",
            "PUBLISH_ZERO_AND_ABORT",
            "TRAJECTORY_STREAM_STALE",
            None,
        )
