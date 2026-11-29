import json

from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import String

from tools.motion_stop_guard import evaluate_stop_evidence
from tools.ros_message_evidence import build_stop_sample


def test_stop_sample_uses_actual_ros_messages():
    truth = Odometry()
    truth.header.stamp.sec = 12
    truth.header.stamp.nanosec = 500_000_000
    truth.twist.twist.linear.x = 0.01
    truth.twist.twist.linear.y = 0.02
    physx = TwistStamped()
    physx.header.stamp.sec = 12
    physx.header.stamp.nanosec = 500_000_000
    physx.twist.linear.x = 0.0
    physx.twist.linear.y = 0.0
    status = String(
        data=json.dumps(
            {
                "state": "COMMANDED_STOP",
                "simulation_time_s": 12.5,
                "wheel_target_rad_s": {
                    "fl": 0.0,
                    "fr": 0.0,
                    "rl": 0.0,
                    "rr": 0.0,
                },
                "wheel_actual_rad_s": {
                    "fl": 0.01,
                    "fr": 0.01,
                    "rl": 0.01,
                    "rr": 0.01,
                },
            }
        )
    )
    sample = build_stop_sample(truth, status, physx, 20.0)
    assert sample["sim_time_s"] == 12.5
    assert abs(sample["planar_speed_m_s"] - (0.01**2 + 0.02**2) ** 0.5) < 1e-12
    assert sample["physx_planar_speed_m_s"] == 0.0
    assert sample["control_status_age_s"] == 0.0
    assert set(sample["wheel_targets"]) == {"fl", "fr", "rl", "rr"}


def test_stop_confirmation_rejects_r2_reverse_and_99_second_cases():
    def messages(sim_s):
        truth = Odometry()
        truth.header.stamp.sec = int(sim_s)
        truth.header.stamp.nanosec = int(round((sim_s % 1.0) * 1e9))
        physx = TwistStamped()
        physx.header = truth.header
        status = String(
            data=json.dumps(
                {
                    "state": "COMMANDED_STOP",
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
        return build_stop_sample(truth, status, physx, sim_s)

    ordered = [messages(value) for value in (1.0, 1.1, 1.6)]
    assert (
        evaluate_stop_evidence(list(reversed(ordered)))["reason"]
        == "NON_MONOTONIC_SIM_TIME"
    )
    long_gap = [messages(1.0), messages(100.0)]
    assert (
        evaluate_stop_evidence(long_gap)["reason"] == "STOP_EVIDENCE_GAP"
    )
