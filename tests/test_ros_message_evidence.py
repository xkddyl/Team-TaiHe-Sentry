import json

from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import String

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
