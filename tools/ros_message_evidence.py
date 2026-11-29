"""ROS message adapters for deterministic safety evidence checks."""

from __future__ import annotations

import json
import math


WHEEL_KEYS = frozenset({"fl", "fr", "rl", "rr"})


def stamp_seconds(message_or_stamp):
    stamp = getattr(message_or_stamp, "header", message_or_stamp)
    stamp = getattr(stamp, "stamp", stamp)
    return float(stamp.sec) + float(stamp.nanosec) * 1.0e-9


def planar_speed(message):
    twist = message.twist if hasattr(message, "twist") else message
    if hasattr(twist, "twist"):
        twist = twist.twist
    return math.hypot(float(twist.linear.x), float(twist.linear.y))


def parse_control_status(message):
    payload = getattr(message, "data", message)
    if isinstance(payload, str):
        payload = json.loads(payload)
    if not isinstance(payload, dict):
        raise ValueError("control status must be a JSON object")
    return payload


def wheel_values(status, field, required=WHEEL_KEYS):
    values = status.get(field, {})
    if not isinstance(values, dict) or set(values) != set(required):
        raise ValueError(f"{field} does not contain exactly {sorted(required)}")
    return {key: float(values[key]) for key in sorted(required)}


def build_stop_sample(truth, control_status, physx_twist, wall_time_s):
    status = parse_control_status(control_status)
    truth_time = stamp_seconds(truth)
    physx_time = stamp_seconds(physx_twist)
    status_time = status.get("simulation_time_s")
    return {
        "sim_time_s": truth_time,
        "wall_time_s": float(wall_time_s),
        "state": status.get("state"),
        "wheel_targets": wheel_values(status, "wheel_target_rad_s"),
        "wheel_actual_rad_s": wheel_values(status, "wheel_actual_rad_s"),
        "planar_speed_m_s": planar_speed(truth),
        "physx_planar_speed_m_s": planar_speed(physx_twist),
        "control_status_age_s": (
            math.inf
            if status_time is None
            else abs(truth_time - float(status_time))
        ),
        "physx_age_s": abs(truth_time - physx_time),
    }
