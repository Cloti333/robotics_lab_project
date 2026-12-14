"""Offline tests of the course mission: where to stop and scan (no ROS graph needed)."""

import cv2
import numpy as np

from delivery_mission.course_mission import cut_path, resample
from drone_navigation.common import GridSpec


def test_stops_clear_of_the_back_of_the_wall():
    spec = GridSpec(0.0, 0.0, 12.0, 6.0, 0.1)
    solid = np.zeros(spec.shape, dtype=bool)
    solid[:, 40] = True  # only the front face of the wall at x = 4.0 is mapped
    known = np.zeros(spec.shape, dtype=bool)
    known[:, :44] = True
    clear = cv2.distanceTransform((~solid).astype(np.uint8), cv2.DIST_L2, 5) * 0.1
    points = resample([(0, [(1.0, 3.0), (11.0, 3.0)])])
    stop = cut_path(points, [known], clear, spec, sweeps=[np.array([1.0, 3.0])])
    x = points[stop][1][0]
    assert 5.6 <= x <= 6.0  # the wall is 0.8 m thick: its back is at 4.8
    assert cut_path(points, [np.ones_like(known)], clear, spec, []) is None


def test_resample_keeps_layers():
    points = resample([(3, [(0, 0), (1, 0)]), (1, [(1, 0), (1, 0.5)])])
    assert [p[0] for p in points].count(1) == 6
    assert np.allclose(points[-1][1], (1, 0.5))
