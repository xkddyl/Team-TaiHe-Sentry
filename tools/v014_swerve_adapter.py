"""V014 four-swerve adapter using the verified measured geometry."""

from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
from swerve_kinematics import SwerveKinematics  # noqa: E402


class V014SwerveAdapter:
    def __init__(self, articulation):
        self.art = articulation
        self.geometry = json.loads(
            (ROOT / "config/swerve_geometry.json").read_text(encoding="utf-8")
        )
        self.contract = json.loads(
            (ROOT / "config/PHYSICAL_CONTROL_CONTRACT.json").read_text(
                encoding="utf-8"
            )
        )
        self.limits = json.loads(
            (ROOT / "config/controller_limits.json").read_text(
                encoding="utf-8"
            )
        )
        self.kin = SwerveKinematics(self.geometry)
        self.sides = tuple(self.contract["wheel_order"])
        self.names = list(articulation.dof_names)
        self.steer_idx = np.asarray(
            [
                self.names.index(self.contract["steer_joint_name"][side])
                for side in self.sides
            ],
            dtype=int,
        )
        self.wheel_idx = np.asarray(
            [
                self.names.index(self.contract["wheel_joint_name"][side])
                for side in self.sides
            ],
            dtype=int,
        )
        self.gimbal_idx = np.asarray(
            [
                self.names.index(name)
                for name in self.contract["gimbal_joint_names"]
            ],
            dtype=int,
        )
        self.physical_rate_scale = np.asarray(
            [
                self.contract["wheel_joint_to_physical_rate_scale"][side]
                for side in self.sides
            ],
            dtype=float,
        )
        self.physical_direction = np.asarray(
            [self.contract["wheel_joint_direction"][side] for side in self.sides],
            dtype=float,
        )
        self.wheel_slip_compensation = float(
            self.limits.get("wheel_slip_compensation", 1.0)
        )
        if not 0.5 <= self.wheel_slip_compensation <= 1.25:
            raise ValueError("Invalid wheel slip compensation")

    def command(self, twist, current_steer, alignment_gate=False):
        command = self.kin.inverse(
            np.asarray(twist, dtype=float),
            np.asarray(current_steer, dtype=float),
            alignment_gate=alignment_gate,
        )
        return {
            "steer_target_rad": command.steer_rad.copy(),
            "wheel_target_rad_s": (
                command.wheel_rad_s
                * self.physical_rate_scale
                * self.physical_direction
                * self.wheel_slip_compensation
            ),
            "applied_twist": command.applied_twist.copy(),
            "scale": float(command.scale),
            "alignment_error_rad": command.alignment_error_rad.copy(),
            "alignment_ready": bool(
                np.all(
                    np.abs(command.alignment_error_rad)
                    <= float(
                        self.geometry.get(
                            "steer_feedback_solver_tolerance_rad", 0.02
                        )
                    )
                    + 0.10
                )
            ),
        }

    def wheel_rates_from_joint_rates(self, joint_rates):
        return (
            np.asarray(joint_rates, dtype=float)
            / self.physical_rate_scale
            / self.physical_direction
        )

    def feedback(self):
        q = self.art.get_dof_positions().numpy()[0].astype(float)
        dq = self.art.get_dof_velocities().numpy()[0].astype(float)
        effort = self.art.get_dof_projected_joint_forces().numpy()[0].astype(float)
        return q, dq, effort
