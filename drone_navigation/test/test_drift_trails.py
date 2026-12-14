import math

import numpy as np

from drone_navigation.drift_trails import apply


def test_correction():
    p = np.array([2.0, 0.0, 1.5])
    assert np.allclose(apply((0, 0, 0), p), p)
    assert np.allclose(apply((1.0, 0.5, math.pi / 2), p), [1.0, 2.5, 1.5])
