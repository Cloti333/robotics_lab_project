"""Offline tests of the height from the lidar and of the odometry drift (needs rclpy)."""

import math

import numpy as np

from drone_navigation.lidar_odom import Drift, SurfaceTracker, floor_height


def scan(height, wall_x=6.0, window=None, max_range=20.0):
    """16 rings x 360 columns in an empty hall: floor, a wall at wall_x, ray by ray."""
    pts = []
    for el in np.linspace(-math.pi / 4, math.pi / 12, 16):
        for az in np.radians(np.arange(-180, 180)):
            d = np.array([math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), math.sin(el)])
            hits = [9.0 / abs(math.cos(el))]
            if d[2] < 0:
                hits.append(-height / d[2])
            if d[0] > 0:
                t = wall_x / d[0]
                y, z = t * d[1], height + t * d[2]
                if window is None or not (abs(y - window[0]) < 0.8 and abs(z - window[1]) < 0.6):
                    hits.append(t)
            if 0.4 < min(hits) < max_range:
                pts.append(min(hits) * d)
    return np.array(pts)


def test_height_low_middle_high():
    for h in (0.45, 0.6, 1.5, 3.5, 4.7):
        assert abs(floor_height(scan(h)) - h) < 0.03, h


def test_window_sill_is_not_the_floor():
    assert abs(floor_height(scan(2.1, wall_x=0.3, window=(0.0, 2.1))) - 2.1) < 0.03


def test_no_floor():
    assert floor_height(np.array([[1.0, 0.0, 0.5]] * 100)) is None


def test_drift():
    d = Drift(0.02, 0.0)
    d.update(-6.0, 1.0, math.pi / 2)
    x, y, turn = d.update(-6.0, 3.0, math.pi / 2)
    assert abs(x - 2.04) < 1e-9 and abs(y) < 1e-9  # 2 m forward in the start frame
    assert abs(turn + math.pi / 2) < 1e-9


def test_table_below_the_drone():
    t = SurfaceTracker()
    z = 1.7
    while z > 0.86:  # descend on a 0.8 m table; below 1.1 m the floor is hidden
        assert abs(t.update(z if z > 1.1 else z - 0.8) - z) < 0.04
        z -= 0.02
    assert abs(t.surface - 0.8) < 0.04
    while z < 1.7:
        assert abs(t.update(z if z > 1.1 else z - 0.8) - z) < 0.04
        z += 0.02
    assert t.surface == 0.0


def test_landing_while_the_lidar_was_paused():
    t = SurfaceTracker()
    assert t.update(1.5) == 1.5
    # next cloud after the landing (0.64 m lower) on the 0.8 m table, floor hidden
    assert abs(t.update(0.06, climb=-0.64) - 0.86) < 1e-9
    assert abs(t.update(1.3, climb=0.44) - 1.3) < 1e-9  # take-off: the floor is back in view
