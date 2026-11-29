from pathlib import Path

import yaml


ROOT = Path(__file__).resolve().parents[4]


def test_critical_slam_config_matches_remediation_contract():
    config = yaml.safe_load(
        (ROOT / "ros2_ws/src/sentry_slam/config/slam.yaml").read_text(
            encoding="utf-8"
        )
    )["sentry_slam"]["ros__parameters"]
    assert config["keyframe_translation_m"] == 0.20
    assert config["loop_keyframe_voxel_size_m"] == 0.10
    assert config["pose_graph_optimize_online"] is False
    assert config["occupancy_ray_stride"] == 1
    assert config["minimum_overwrite_keyframes"] == 20
    assert config["occupancy_min_height_m"] == 0.12
    assert config["occupancy_max_height_m"] == 1.50
    assert config["icp_min_normal_observability_ratio"] == 0.001
    assert config["profile_enabled"] is False
