import numpy as np

from sentry_slam.preprocess import filter_base_points


def test_preprocess_ground_and_range_use_sensor_origin():
    points = np.asarray(
        [
            [1.0, 0.0, 0.0],
            [0.1, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [np.nan, 0.0, 0.0],
        ]
    )
    filtered, stats = filter_base_points(
        points,
        sensor_origin=[0.0, 0.0, 0.0],
        minimum_range_m=0.35,
        maximum_range_m=25.0,
        ground_filter_enabled=True,
        ground_y_threshold_m=0.08,
    )
    assert stats["finite_count"] == 3
    assert stats["range_count"] == 2
    assert stats["ground_removed_count"] == 1
    assert stats["self_filtered_count"] == 0
    assert filtered.shape == (1, 3)
    assert stats["self_filter_status"].startswith("DISABLED")


def test_preprocess_self_filter_is_explicit_when_enabled():
    points = np.asarray(
        [[0.1, 0.0, 0.1], [1.0, 0.0, 0.0]],
        dtype=float,
    )
    filtered, stats = filter_base_points(
        points,
        sensor_origin=[0.0, 0.0, 0.0],
        minimum_range_m=0.0,
        maximum_range_m=25.0,
        self_filter_max_radius_m=0.3,
    )
    assert stats["self_filtered_count"] == 1
    assert stats["self_filter_status"] == "GEOMETRIC_CYLINDER"
    assert len(filtered) == 1
