import numpy as np
import pytest
from tools.acceleration_sampling import derivatives


@pytest.mark.parametrize("samples,step", [
    (1, 1), (np.empty((3, 0)), 1), ([0, 1, 4], [1]),
    ([0, 1, 4], 1e-300), ([0, np.nan, 1], 1),
    ([0, 1, 4], 0), ([0, 1, 4], float("inf")),
])
def test_invalid_measurements_rejected(samples, step):
    with pytest.raises(ValueError):
        derivatives(samples, step)


def test_quadratic_exact_in_two_dimensions():
    t = np.arange(9) / 4
    samples = np.column_stack((3*t*t + 2*t, -t*t))
    velocity, acceleration = derivatives(samples, .25)
    np.testing.assert_allclose(velocity, np.column_stack((6*t[1:-1]+2, -2*t[1:-1])))
    np.testing.assert_allclose(acceleration, np.tile([6, -2], (7, 1)))
