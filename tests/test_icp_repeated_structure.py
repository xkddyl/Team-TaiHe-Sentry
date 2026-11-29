import numpy as np
from scipy.spatial import cKDTree


def test_repeated_structure_produces_ambiguous_equal_rmse():
    pattern = np.asarray(
        [
            [0.0, 0.0, 0.0],
            [0.0, 0.2, 0.0],
            [0.0, 0.0, 0.4],
            [0.0, 0.6, 0.1],
        ]
    )
    first = pattern.copy()
    second = pattern + np.array([2.0, 0.0, 0.0])
    source = pattern
    target_map = np.vstack((first, second))
    tree = cKDTree(target_map)
    identity_distances, _ = tree.query(source)
    shifted_distances, _ = tree.query(source + np.array([2.0, 0.0, 0.0]))
    identity_rmse = float(np.sqrt(np.mean(identity_distances**2)))
    shifted_rmse = float(np.sqrt(np.mean(shifted_distances**2)))
    assert identity_rmse == 0.0
    assert shifted_rmse == identity_rmse
    # This equality is why RMSE alone cannot prove a unique global pose.
