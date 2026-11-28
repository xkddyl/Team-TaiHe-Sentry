"""Persistent V014 ROS 2 four-swerve control and feedback runtime."""

from __future__ import annotations

import asyncio
import json
import math
import os
import time
import traceback
from datetime import datetime, timezone
from pathlib import Path

import numpy as np
import omni.timeline
import omni.usd


ROOT = Path(__file__).resolve().parents[1]
def resolve_path(value):
    path = Path(os.path.expandvars(str(value)))
    return path.resolve() if path.is_absolute() else (ROOT / path).resolve()


CONFIG = json.loads(
    (ROOT / "config/S_ROS_FUSION_01_V014_2.json").read_text(encoding="utf-8")
)
LIMITS = json.loads(
    (ROOT / "config/controller_limits.json").read_text(encoding="utf-8")
)
SCENE = resolve_path(CONFIG["scene"])
MAPPING_SCENE = resolve_path(CONFIG["mapping_scene"])
OPENCALIB_CONFIG = json.loads(
    (ROOT / "config/S_ROS_FUSION_01_V014_2_OPENCALIB.json").read_text(
        encoding="utf-8"
    )
)
OPENCALIB_SCENE = resolve_path(OPENCALIB_CONFIG["scene"])
STOP_REQUEST = ROOT / "runtime/motion_stop.request"
OUTPUT = ROOT / "runs/v014_control_runtime"
PROGRESS = OUTPUT / "PROGRESS.jsonl"


def stamp_from_seconds(value: float):
    from builtin_interfaces.msg import Time

    seconds = int(math.floor(value))
    return Time(
        sec=seconds,
        nanosec=int((float(value) - seconds) * 1_000_000_000),
    )


def clamp_twist(twist):
    vector = np.asarray(twist, dtype=float)
    if vector.shape != (3,) or not np.isfinite(vector).all():
        return np.zeros(3, dtype=float), False
    planar = vector[:2]
    max_planar = float(LIMITS["max_translation_m_s"])
    norm = float(np.linalg.norm(planar))
    if norm > max_planar:
        planar *= max_planar / norm
    angular = float(
        np.clip(
            vector[2],
            -float(LIMITS["max_yaw_rate_rad_s"]),
            float(LIMITS["max_yaw_rate_rad_s"]),
        )
    )
    return np.array([planar[0], planar[1], angular]), True


def rate_limit(current, desired, max_delta):
    current = np.asarray(current, dtype=float)
    desired = np.asarray(desired, dtype=float)
    return current + np.clip(desired - current, -max_delta, max_delta)


async def main():
    import isaacsim.core.experimental.utils.app as app_utils
    import rclpy
    from geometry_msgs.msg import Twist, TwistStamped
    from isaacsim.core.experimental.prims import Articulation
    from isaacsim.sensors.experimental.physics import ContactSensor
    from isaacsim.core.simulation_manager import SimulationManager
    from nav_msgs.msg import Odometry
    from omni.physx import get_physx_simulation_interface
    from pxr import PhysicsSchemaTools, UsdUtils
    from rclpy.qos import (
        QoSHistoryPolicy,
        QoSProfile,
        QoSReliabilityPolicy,
    )
    from sensor_msgs.msg import JointState
    from std_msgs.msg import Bool, Float64, String

    import sys

    sys.path.insert(0, str(ROOT / "tools"))

    def load_source_module(module_name, path):
        import types

        module = types.ModuleType(module_name)
        module.__file__ = str(path)
        sys.modules[module_name] = module
        exec(
            compile(
                path.read_text(encoding="utf-8"),
                str(path),
                "exec",
                dont_inherit=True,
            ),
            module.__dict__,
        )
        return module

    load_source_module(
        "swerve_kinematics", ROOT / "tools/swerve_kinematics.py"
    )
    adapter_module = load_source_module(
        "v014_swerve_adapter_runtime",
        ROOT / "tools/v014_swerve_adapter.py",
    )
    V014SwerveAdapter = adapter_module.V014SwerveAdapter

    OUTPUT.mkdir(parents=True, exist_ok=True)
    PROGRESS.write_text("", encoding="utf-8")
    timeline = omni.timeline.get_timeline_interface()
    context = omni.usd.get_context()
    stage = context.get_stage()
    active_scene = (
        Path(context.get_stage_url()).resolve() if context.get_stage_url() else None
    )
    if not stage or active_scene not in {
        SCENE.resolve(),
        MAPPING_SCENE.resolve(),
        OPENCALIB_SCENE.resolve(),
    }:
        raise RuntimeError(
            "V015.2 field/mapping/OpenCalib must already be the active Stage"
        )

    if not rclpy.ok():
        rclpy.init(args=None)
    node = rclpy.create_node("v014_motion_runtime")
    reliable = QoSProfile(
        reliability=QoSReliabilityPolicy.RELIABLE,
        history=QoSHistoryPolicy.KEEP_LAST,
        depth=20,
    )
    joint_publisher = node.create_publisher(
        JointState, CONFIG["ros2"]["joint_states_topic"], reliable
    )
    odom_publisher = node.create_publisher(
        Odometry, CONFIG["ros2"]["wheel_odom_topic"], reliable
    )
    status_publisher = node.create_publisher(
        String, CONFIG["ros2"]["control_status_topic"], reliable
    )
    physx_twist_publisher = node.create_publisher(
        TwistStamped, "/sentry/physx/root_twist", reliable
    )
    state = {
        "twist": np.zeros(3, dtype=float),
        "last_command_sim_s": None,
        "command_count": 0,
        "emergency_stop": False,
        "rejected_commands": 0,
        "sample_count": 0,
        "estop_count": 0,
        "timeout_count": 0,
        "play_epochs": 0,
        "gimbal_targets": np.zeros(2, dtype=float),
        "last_gimbal_command_sim_s": None,
        "gimbal_command_count": 0,
    }

    def command_callback(message):
        candidate = np.array(
            [
                float(message.linear.x),
                float(message.linear.y),
                float(message.angular.z),
            ],
            dtype=float,
        )
        if not np.isfinite(candidate).all():
            state["rejected_commands"] += 1
            return
        state["twist"] = candidate
        state["last_command_sim_s"] = float(
            SimulationManager.get_simulation_time()
        )
        state["command_count"] += 1

    def emergency_callback(message):
        value = bool(message.data)
        if value and not state["emergency_stop"]:
            state["estop_count"] += 1
        state["emergency_stop"] = value

    def gimbal_callback(index, message):
        value = float(message.data)
        if not math.isfinite(value):
            return
        limit = float(
            CONFIG["control"][
                "gimbal_yaw_limit_rad"
                if index == 0
                else "gimbal_pitch_limit_rad"
            ]
        )
        state["gimbal_targets"][index] = max(-limit, min(limit, value))
        state["last_gimbal_command_sim_s"] = float(
            SimulationManager.get_simulation_time()
        )
        state["gimbal_command_count"] += 1

    node.create_subscription(
        Twist, CONFIG["control"]["command_topic"], command_callback, reliable
    )
    node.create_subscription(
        Bool,
        CONFIG["control"]["emergency_stop_topic"],
        emergency_callback,
        reliable,
    )
    node.create_subscription(
        Float64,
        CONFIG["control"]["gimbal_yaw_command_topic"],
        lambda message: gimbal_callback(0, message),
        reliable,
    )
    node.create_subscription(
        Float64,
        CONFIG["control"]["gimbal_pitch_command_topic"],
        lambda message: gimbal_callback(1, message),
        reliable,
    )

    art = None
    adapter = None
    zero = None
    position_target = None
    velocity_target = None
    body_ids = None
    active_play = False
    contact_sensors = None
    native = get_physx_simulation_interface()
    sim_time_previous = None
    odom_pose = np.zeros(3, dtype=float)
    odom_yaw = 0.0
    latest_twist = np.zeros(3, dtype=float)
    alignment_ready = False
    last_publish_sim_s = -1.0
    last_control_sim_s = None
    start_step = None
    exit_reason = None

    def progress(event, **extra):
        row = {
            "time_utc": datetime.now(timezone.utc).isoformat(),
            "event": event,
            **extra,
        }
        with PROGRESS.open("a", encoding="utf-8") as stream:
            stream.write(json.dumps(row, separators=(",", ":")) + "\n")

    async def initialize_after_play():
        nonlocal art, adapter, zero, position_target, velocity_target
        nonlocal body_ids, start_step, odom_pose, odom_yaw, contact_sensors
        nonlocal sim_time_previous
        nonlocal alignment_ready
        progress("initialize_after_play_start")
        # SimulationManager invalidates tensor entities at Stop. Isaac creates
        # the new views on the first Play frames, so wait for that transition
        # before constructing the Articulation wrapper.
        for _ in range(12):
            await app_utils.update_app_async(steps=1)
        progress("after_warmup_updates")
        art = Articulation(CONFIG["base_link"])
        progress(
            "after_articulation_create",
            valid=bool(art.is_physics_tensor_entity_valid()),
        )
        names = [str(name) for name in art.dof_names]
        if len(names) != 10 or set(names) != set(CONFIG["active_joint_names"]):
            raise RuntimeError(f"unexpected V014 DOF mapping: {names}")
        adapter = V014SwerveAdapter(art)
        zero = np.zeros((1, len(names)), dtype=np.float32)
        q_now = art.get_dof_positions().numpy().astype(np.float32)
        art.set_dof_position_targets(q_now)
        art.set_dof_velocity_targets(zero)
        stiffness = zero.copy()
        damping = zero.copy()
        stiffness[0, adapter.steer_idx] = CONFIG["control"][
            "steer_stiffness"
        ]
        damping[0, adapter.steer_idx] = CONFIG["control"]["steer_damping"]
        stiffness[0, adapter.gimbal_idx] = CONFIG["control"][
            "gimbal_stiffness"
        ]
        damping[0, adapter.gimbal_idx] = CONFIG["control"][
            "gimbal_damping"
        ]
        damping[0, adapter.wheel_idx] = np.array(
            [0.1, 0.1, 3.0, 3.0], dtype=np.float32
        )
        art.set_dof_gains(stiffnesses=stiffness, dampings=damping)
        effort = zero.copy()
        effort[0, adapter.steer_idx] = CONFIG["control"][
            "steer_effort_limit_nm"
        ]
        effort[0, adapter.wheel_idx] = CONFIG["control"][
            "wheel_effort_limit_nm"
        ]
        effort[0, adapter.gimbal_idx] = CONFIG["control"][
            "gimbal_effort_limit_nm"
        ]
        art.set_dof_max_efforts(effort)
        max_velocity = np.full_like(zero, 0.5)
        max_velocity[0, adapter.steer_idx] = float(
            LIMITS["max_steer_rate_rad_s"]
        )
        max_velocity[0, adapter.wheel_idx] = float(
            LIMITS["wheel_feedback_abs_limit_rad_s"]
        )
        art.set_dof_max_velocities(max_velocity)
        position_target = q_now.copy()
        velocity_target = zero.copy()
        stage_id = UsdUtils.StageCache.Get().GetId(stage).ToLongInt()
        body_ids = [
            PhysicsSchemaTools.sdfPathToInt(CONFIG["base_link"]),
            *[
                PhysicsSchemaTools.sdfPathToInt(
                    f"{CONFIG['base_link']}/steer_{side}_Link/"
                    f"wheel_{side}_Link"
                )
                for side in ("fl", "fr", "rl", "rr")
            ],
        ]
        contact_sensors = {
            side: ContactSensor(
                f"{CONFIG['base_link']}/steer_{side}_Link/"
                f"wheel_{side}_Link/SPFI_EngineeringCollision/ContactSensor"
            )
            for side in ("fl", "fr", "rl", "rr")
        }
        state["last_command_sim_s"] = None
        state["twist"] = np.zeros(3, dtype=float)
        state["gimbal_targets"] = np.zeros(2, dtype=float)
        state["last_gimbal_command_sim_s"] = None
        state["gimbal_command_count"] = 0
        state["play_epochs"] += 1
        alignment_ready = False
        odom_pose = np.zeros(3, dtype=float)
        odom_yaw = 0.0
        sim_time_previous = None
        start_step = int(SimulationManager.get_num_physics_steps())
        progress("initialize_after_play_complete")
        node.get_logger().info("V014 motion runtime initialized after Play")

    def contact_snapshot(sim_s):
        if contact_sensors is None:
            return {}
        result = {}

        def reading_value(reading, name, default):
            if isinstance(reading, dict):
                return reading.get(name, default)
            try:
                return reading[name]
            except (KeyError, TypeError, IndexError):
                return getattr(reading, name, default)

        for side, sensor in contact_sensors.items():
            try:
                reading = sensor.get_data()
                result[side] = {
                    "in_contact": bool(
                        reading_value(reading, "in_contact", False)
                    ),
                    "force": float(reading_value(reading, "force", 0.0)),
                    "number_of_contacts": int(
                        reading_value(reading, "number_of_contacts", 0)
                    ),
                    "time": float(reading_value(reading, "time", sim_s)),
                }
            except Exception as exc:
                result[side] = {"error": repr(exc)}
        return result

    def publish_state(sim_s, q, dq, effort, control_state, extra):
        nonlocal odom_pose, odom_yaw, sim_time_previous, last_publish_sim_s
        stamp = stamp_from_seconds(sim_s)
        root_linear = np.zeros(3, dtype=float)
        root_angular = np.zeros(3, dtype=float)
        try:
            linear_wp, angular_wp = art.get_velocities()
            root_linear = linear_wp.numpy()[0].astype(float)
            root_angular = angular_wp.numpy()[0].astype(float)
        except Exception:
            pass
        physx_twist = TwistStamped()
        physx_twist.header.stamp = stamp
        physx_twist.header.frame_id = "world"
        physx_twist.twist.linear.x = float(root_linear[0])
        physx_twist.twist.linear.y = float(root_linear[1])
        physx_twist.twist.linear.z = float(root_linear[2])
        physx_twist.twist.angular.x = float(root_angular[0])
        physx_twist.twist.angular.y = float(root_angular[1])
        physx_twist.twist.angular.z = float(root_angular[2])
        physx_twist_publisher.publish(physx_twist)
        joints = JointState()
        joints.header.stamp = stamp
        joints.name = list(art.dof_names)
        joints.position = [float(value) for value in q]
        joints.velocity = [float(value) for value in dq]
        joints.effort = [float(value) for value in effort]
        joint_publisher.publish(joints)

        q_steer = q[adapter.steer_idx]
        wheel_rates = adapter.wheel_rates_from_joint_rates(
            dq[adapter.wheel_idx]
        )
        wheel_rates[
            np.abs(wheel_rates)
            < float(CONFIG["odometry"]["wheel_rate_deadband_rad_s"])
        ] = 0.0
        try:
            reconstruction = adapter.kin.forward(q_steer, wheel_rates)
            measured_twist = np.asarray(
                reconstruction["twist"], dtype=float
            )
        except ValueError:
            measured_twist = np.zeros(3, dtype=float)
            reconstruction = {
                "rms_m_s": None,
                "condition": None,
                "valid_wheels": [],
                "degraded": True,
            }
        if sim_time_previous is None or sim_s <= sim_time_previous:
            dt = 0.0
        else:
            dt = min(sim_s - sim_time_previous, float(LIMITS["max_dt_s"]))
        sim_time_previous = sim_s
        if dt > 0:
            mid_yaw = odom_yaw + 0.5 * float(measured_twist[2]) * dt
            odom_pose[0] += (
                float(measured_twist[0]) * math.cos(mid_yaw)
                - float(measured_twist[1]) * math.sin(mid_yaw)
            ) * dt
            odom_pose[1] += (
                float(measured_twist[0]) * math.sin(mid_yaw)
                + float(measured_twist[1]) * math.cos(mid_yaw)
            ) * dt
            odom_yaw = math.atan2(
                math.sin(odom_yaw + float(measured_twist[2]) * dt),
                math.cos(odom_yaw + float(measured_twist[2]) * dt),
            )
        odometry = Odometry()
        odometry.header.stamp = stamp
        odometry.header.frame_id = CONFIG["odometry"]["frame_id"]
        odometry.child_frame_id = CONFIG["odometry"]["child_frame_id"]
        odometry.pose.pose.position.x = float(odom_pose[0])
        odometry.pose.pose.position.y = float(odom_pose[1])
        odometry.pose.pose.position.z = 0.0
        odometry.pose.pose.orientation.z = float(math.sin(odom_yaw / 2.0))
        odometry.pose.pose.orientation.w = float(math.cos(odom_yaw / 2.0))
        odometry.twist.twist.linear.x = float(measured_twist[0])
        odometry.twist.twist.linear.y = float(measured_twist[1])
        odometry.twist.twist.angular.z = float(measured_twist[2])
        for index in range(6):
            odometry.pose.covariance[index * 6 + index] = 0.02
            odometry.twist.covariance[index * 6 + index] = 0.05
        odom_publisher.publish(odometry)

        status = {
            "schema": "S-ROS-FUSION-01-V015-3-CONTROL-STATUS-001",
            "state": control_state,
            "simulation_time_s": float(sim_s),
            "command": [float(value) for value in state["twist"]],
            "clamped_applied_twist": [
                float(value) for value in latest_twist
            ],
            "emergency_stop": state["emergency_stop"],
            "command_count": state["command_count"],
            "command_age_s": (
                None
                if state["last_command_sim_s"] is None
                else float(sim_s - state["last_command_sim_s"])
            ),
            "command_timeout_s": CONFIG["control"]["command_timeout_s"],
            "steer_actual_rad": dict(
                zip(
                    adapter.sides,
                    q[adapter.steer_idx].tolist(),
                    strict=True,
                )
            ),
            "steer_target_rad": dict(
                zip(
                    adapter.sides,
                    position_target[0, adapter.steer_idx].tolist(),
                    strict=True,
                )
            ),
            "steer_alignment_error_rad": dict(
                zip(
                    adapter.sides,
                    (
                        position_target[0, adapter.steer_idx]
                        - q[adapter.steer_idx]
                    ).tolist(),
                    strict=True,
                )
            ),
            "alignment_ready": bool(alignment_ready),
            "wheel_actual_rad_s": dict(
                zip(
                    adapter.sides,
                    dq[adapter.wheel_idx].tolist(),
                    strict=True,
                )
            ),
            "wheel_target_rad_s": dict(
                zip(
                    adapter.sides,
                    velocity_target[0, adapter.wheel_idx].tolist(),
                    strict=True,
                )
            ),
            "wheel_contacts": contact_snapshot(sim_s),
            "gimbal_actual_rad": {
                "yaw1_joint": float(q[adapter.gimbal_idx[0]]),
                "pitch_joint": float(q[adapter.gimbal_idx[1]]),
            },
            "gimbal_target_rad": {
                "yaw1_joint": float(
                    position_target[0, adapter.gimbal_idx[0]]
                ),
                "pitch_joint": float(
                    position_target[0, adapter.gimbal_idx[1]]
                ),
            },
            "gimbal_command_count": state["gimbal_command_count"],
            "odom_pose": {
                "x": float(odom_pose[0]),
                "y": float(odom_pose[1]),
                "yaw": float(odom_yaw),
            },
            "wheel_reconstruction_rms_m_s": reconstruction["rms_m_s"],
            "wheel_reconstruction_condition": reconstruction["condition"],
            "degraded_wheel_feedback": reconstruction["degraded"],
            "physx_root_linear_velocity_world_m_s": root_linear.tolist(),
            "physx_root_angular_velocity_world_rad_s": root_angular.tolist(),
            "physx_root_planar_speed_m_s": float(
                np.linalg.norm(root_linear[:2])
            ),
            **extra,
        }
        status_publisher.publish(
            String(data=json.dumps(status, separators=(",", ":")))
        )
        state["sample_count"] += 1
        last_publish_sim_s = sim_s

    try:
        progress("runtime_loop_started", playing=bool(timeline.is_playing()))
        while not STOP_REQUEST.is_file():
            loop_started = time.monotonic()
            rclpy.spin_once(node, timeout_sec=0.0)
            playing = bool(timeline.is_playing())
            if not playing:
                exit_reason = "TIMELINE_STOPPED"
                progress("runtime_exit", reason=exit_reason)
                break
            tensor_valid = False
            if active_play and art is not None:
                try:
                    tensor_valid = bool(
                        art.is_physics_tensor_entity_valid()
                    )
                except (AttributeError, RuntimeError):
                    tensor_valid = False
            if not active_play or not tensor_valid:
                if active_play and art is not None and not tensor_valid:
                    exit_reason = "ARTICULATION_INVALIDATED"
                    progress("runtime_exit", reason=exit_reason)
                    break
                await initialize_after_play()
                active_play = True

            if art is not None:
                sim_s = float(SimulationManager.get_simulation_time())
                q = art.get_dof_positions().numpy()[0].astype(float)
                dq = art.get_dof_velocities().numpy()[0].astype(float)
                effort = (
                    art.get_dof_projected_joint_forces()
                    .numpy()[0]
                    .astype(float)
                )
                for body_id in body_ids:
                    native.wake_up(
                        UsdUtils.StageCache.Get()
                        .GetId(stage)
                        .ToLongInt(),
                        body_id,
                    )
                command_valid = True
                applied, command_valid = clamp_twist(state["twist"])
                age = (
                    None
                    if state["last_command_sim_s"] is None
                    else sim_s - state["last_command_sim_s"]
                )
                if last_control_sim_s is None or sim_s <= last_control_sim_s:
                    control_dt = float(CONFIG["physics_dt_s"])
                else:
                    control_dt = min(
                        sim_s - last_control_sim_s,
                        float(LIMITS["max_dt_s"]),
                    )
                last_control_sim_s = sim_s
                if state["emergency_stop"]:
                    control_state = "EMERGENCY_STOPPED"
                    applied = np.zeros(3, dtype=float)
                    velocity_target[0, adapter.wheel_idx] = 0.0
                    alignment_ready = False
                elif not command_valid:
                    control_state = "INVALID_COMMAND_STOPPED"
                    applied = np.zeros(3, dtype=float)
                    velocity_target[0, adapter.wheel_idx] = 0.0
                    alignment_ready = False
                elif age is None:
                    control_state = "WAITING_FOR_COMMAND"
                    applied = np.zeros(3, dtype=float)
                    velocity_target[0, adapter.wheel_idx] = rate_limit(
                        velocity_target[0, adapter.wheel_idx],
                        np.zeros(4),
                        float(LIMITS["max_wheel_accel_rad_s2"]) * control_dt,
                    )
                    alignment_ready = False
                elif age > float(CONFIG["control"]["command_timeout_s"]):
                    control_state = "COMMAND_TIMEOUT_STOPPED"
                    applied = np.zeros(3, dtype=float)
                    velocity_target[0, adapter.wheel_idx] = rate_limit(
                        velocity_target[0, adapter.wheel_idx],
                        np.zeros(4),
                        float(LIMITS["max_wheel_accel_rad_s2"]) * control_dt,
                    )
                    state["timeout_count"] += 1
                    alignment_ready = False
                elif float(np.linalg.norm(applied)) < 1.0e-8:
                    control_state = "COMMANDED_STOP"
                    velocity_target[0, adapter.wheel_idx] = rate_limit(
                        velocity_target[0, adapter.wheel_idx],
                        np.zeros(4),
                        float(LIMITS["max_wheel_accel_rad_s2"]) * control_dt,
                    )
                    alignment_ready = False
                else:
                    control_state = "RUNNING"
                    result = adapter.command(
                        applied,
                        q[adapter.steer_idx],
                        alignment_gate=True,
                    )
                    applied = result["applied_twist"]
                    alignment_ready = bool(result["alignment_ready"])
                    current_steer = position_target[0, adapter.steer_idx]
                    desired_steer = result["steer_target_rad"]
                    steer_delta = (
                        desired_steer - current_steer + np.pi
                    ) % (2.0 * np.pi) - np.pi
                    position_target[0, adapter.steer_idx] = (
                        current_steer
                        + np.clip(
                            steer_delta,
                            -float(LIMITS["max_steer_rate_rad_s"])
                            * control_dt,
                            float(LIMITS["max_steer_rate_rad_s"])
                            * control_dt,
                        )
                    )
                    velocity_target[0, adapter.wheel_idx] = rate_limit(
                        velocity_target[0, adapter.wheel_idx],
                        result["wheel_target_rad_s"],
                        float(LIMITS["max_wheel_accel_rad_s2"]) * control_dt,
                    )
                gimbal_age = (
                    None
                    if state["last_gimbal_command_sim_s"] is None
                    else sim_s - state["last_gimbal_command_sim_s"]
                )
                gimbal_desired = state["gimbal_targets"].copy()
                if (
                    gimbal_age is None
                    or gimbal_age
                    > float(CONFIG["control"]["gimbal_command_timeout_s"])
                ):
                    gimbal_desired[:] = 0.0
                gimbal_delta = (
                    gimbal_desired
                    - position_target[0, adapter.gimbal_idx]
                    + np.pi
                ) % (2.0 * np.pi) - np.pi
                position_target[0, adapter.gimbal_idx] += np.clip(
                    gimbal_delta,
                    -float(CONFIG["control"]["gimbal_max_rate_rad_s"])
                    * control_dt,
                    float(CONFIG["control"]["gimbal_max_rate_rad_s"])
                    * control_dt,
                )
                latest_twist = np.asarray(applied, dtype=float)
                art.set_dof_position_targets(position_target)
                art.set_dof_velocity_targets(velocity_target)
                await app_utils.update_app_async(steps=1)
                try:
                    tensor_valid_after = bool(
                        art.is_physics_tensor_entity_valid()
                    )
                    if not tensor_valid_after:
                        raise RuntimeError(
                            "articulation invalidated during app update"
                        )
                    q_after = art.get_dof_positions().numpy()[0].astype(float)
                    dq_after = (
                        art.get_dof_velocities().numpy()[0].astype(float)
                    )
                    effort_after = (
                        art.get_dof_projected_joint_forces()
                        .numpy()[0]
                        .astype(float)
                    )
                except (AssertionError, RuntimeError):
                    exit_reason = "ARTICULATION_INVALIDATED_DURING_STEP"
                    progress("articulation_invalid_after_update")
                    break
                sim_s = float(SimulationManager.get_simulation_time())
                if sim_s - last_publish_sim_s >= 0.015:
                    publish_state(
                        sim_s,
                        q_after,
                        dq_after,
                        effort_after,
                        control_state,
                        {},
                    )
            else:
                await app_utils.update_app_async(steps=1)
            delay = 1.0 / 60.0 - (time.monotonic() - loop_started)
            if delay > 0:
                await asyncio.sleep(delay)
    except Exception as exc:
        (OUTPUT / "RUNTIME_ERROR.json").write_text(
            json.dumps(
                {
                    "status": "V014_MOTION_RUNTIME_ERROR",
                    "timestamp_utc": datetime.now(timezone.utc).isoformat(),
                    "error": str(exc),
                    "traceback": traceback.format_exc(),
                },
                indent=2,
            )
            + "\n",
            encoding="utf-8",
        )
        raise
    finally:
        result = {
            "status": "V014_MOTION_RUNTIME_STOPPED",
            "timestamp_utc": datetime.now(timezone.utc).isoformat(),
            "scene": str(active_scene),
            "timeline_playing_at_exit": bool(timeline.is_playing()),
            "exit_reason": exit_reason,
            "command_count": state["command_count"],
            "sample_count": state["sample_count"],
            "rejected_commands": state["rejected_commands"],
            "estop_count": state["estop_count"],
            "timeout_count": state["timeout_count"],
            "play_epochs": state["play_epochs"],
            "physics_steps_in_last_epoch": (
                None
                if start_step is None
                else int(
                    SimulationManager.get_num_physics_steps() - start_step
                )
            ),
            "node_destroyed": False,
        }
        node.destroy_node()
        result["node_destroyed"] = True
        if rclpy.ok():
            rclpy.shutdown()
        (OUTPUT / "STOPPED.json").write_text(
            json.dumps(result, indent=2, allow_nan=False) + "\n",
            encoding="utf-8",
        )
        STOP_REQUEST.unlink(missing_ok=True)
        print(json.dumps(result))


await main()
