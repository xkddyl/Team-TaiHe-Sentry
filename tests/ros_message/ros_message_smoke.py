#!/usr/bin/env python3
"""ROS-message-only smoke test used by the lightweight GitHub Actions job."""

import json
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import String

from tools.ros_message_evidence import build_stop_sample


def main():
    truth = Odometry()
    truth.header.stamp.sec = 1
    truth.twist.twist.linear.x = 0.0
    physx = TwistStamped()
    physx.header.stamp.sec = 1
    status = String(
        data=json.dumps(
            {
                "state": "COMMANDED_STOP",
                "simulation_time_s": 1.0,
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
    sample = build_stop_sample(truth, status, physx, 2.0)
    assert sample["sim_time_s"] == 1.0
    assert math.isclose(sample["physx_age_s"], 0.0)
    print("ROS_MESSAGE_SMOKE_PASS")


if __name__ == "__main__":
    main()
