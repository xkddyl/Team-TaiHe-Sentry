import numpy as np

from tools.audit_coordinate_contract import audit, rotate_vector


def test_physical_base_uses_minus_y_as_chassis_up():
    quaternion = [0.0009222328662872314, 0.709159255027771,
                  -0.7050467729568481, -0.0012169883120805025]
    up = rotate_vector(quaternion, [0.0, -1.0, 0.0])
    down = rotate_vector(quaternion, [0.0, 1.0, 0.0])
    assert up[2] > 0.99
    assert down[2] < -0.99


def test_r2_audit_detects_missing_base_to_slam_rotation():
    result = audit()
    assert result["physical_chassis_up_world_alignment"] > 0.99
    assert result["slam_consumes_base_frame_points_directly"]
    assert result["status"] == "FAIL_BASE_TO_SLAM_FRAME_ROTATION_MISSING"
