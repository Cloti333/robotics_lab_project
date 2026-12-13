"""Offline tests of the exploration goal choice (needs rclpy and nav2_msgs installed)."""

import numpy as np
from drone_navigation.common import GridSpec
from drone_navigation.coverage_explorer import choose_goal, path_distance

SPEC = GridSpec(0.0, 0.0, 20.0, 10.0, 0.2)


def test_nearby_block_before_a_larger_far_one():
    cand = np.zeros(SPEC.shape, dtype=bool)
    cand[20:26, 20:26] = True  # 36 cells at (4..5, 4..5)
    cand[20:30, 80:90] = True  # 100 cells at (16..18, 4..6)
    goal, _ = choose_goal(cand, SPEC, (2.0, 4.5), 2.0, 8, [], 1.0)
    assert goal[0] < 6.0


def test_unreachable_cells_are_no_goals():
    free = np.ones(SPEC.shape, dtype=bool)
    free[:, 50] = False  # wall at x = 10
    dist = path_distance(free, (10, 20), SPEC.resolution)
    assert np.isinf(dist[20, 80]) and abs(dist[20, 30] - 4.0) < 1e-6
    cand = np.zeros(SPEC.shape, dtype=bool)
    cand[20:30, 80:90] = True
    assert choose_goal(cand, SPEC, (2.0, 4.0), 2.0, 8, [], 1.0, dist) == (None, None)
