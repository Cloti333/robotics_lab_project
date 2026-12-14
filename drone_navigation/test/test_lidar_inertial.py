"""The estimator flies through the real obstacle course (ray casting), with noisy sensors."""

import math
import os

import numpy as np
import yaml

from drone_navigation.lidar_inertial import (
    GRAVITY, LidarInertial, exp_so3, log_so3)

COURSE = os.path.join(os.path.dirname(__file__), "..", "..", "kuka_gazebo", "world",
                      "obstacle_course.yaml")


def boxes():
    with open(COURSE) as f:
        c = yaml.safe_load(f)
    out = [b for b in c["boxes"] + c["table"]]
    x0, x1, y0, y1 = c["x_min"], c["x_max"], c["y_min"], c["y_max"]
    xm, ym, lx, ly = (x0 + x1) / 2, (y0 + y1) / 2, x1 - x0, y1 - y0
    out += [[xm, ym, -0.5, lx + 2, ly + 2, 1], [x0 - .5, ym, 4, 1, ly, 10], [x1 + .5, ym, 4, 1, ly, 10],
            [xm, y0 - .5, 4, lx, 1, 10], [xm, y1 + .5, 4, lx, 1, 10], [21.8, 0, 0.75, 0.6, 0.6, 0.1]]
    return np.array(out, dtype=float)


EL, AZ = np.meshgrid(np.linspace(-math.pi / 4, math.pi / 12, 16), np.radians(np.arange(-180, 180)),
                     indexing="ij")
RAYS = np.stack([np.cos(EL) * np.cos(AZ), np.cos(EL) * np.sin(AZ), np.sin(EL)], axis=-1)


def cast(p, rot, solid, rng):
    d = (RAYS @ rot.T)[..., None, :]
    with np.errstate(divide="ignore", invalid="ignore"):
        a = (solid[:, :3] - solid[:, 3:] / 2 - p) / d
        b = (solid[:, :3] + solid[:, 3:] / 2 - p) / d
    near, far = np.minimum(a, b).max(axis=-1), np.maximum(a, b).min(axis=-1)
    t = np.where((near < far) & (near > 0), near, np.inf).min(axis=-1)
    t = np.where((t > 0.4) & (t < 20), t + rng.normal(0, 0.01, t.shape), np.nan)
    return RAYS * t[..., None]


def fly(waypoints, speed=1.3, lidar_hz=5, seed=1):
    """Smooth flight along the waypoints (world, yaw pi as in the mission). Returns errors."""
    rng, solid, dt = np.random.default_rng(seed), boxes(), 0.008
    start_rot = np.diag([-1.0, -1.0, 1.0])
    bias_g, bias_a = rng.normal(0, 0.005, 3), rng.normal(0, 0.05, 3)
    p, v, yaw = np.array(waypoints[0], dtype=float), np.zeros(3), 0.0
    f = LidarInertial()
    rot = start_rot.copy()
    still = np.array([rot.T @ -GRAVITY + bias_a + rng.normal(0, 0.03, 3) for _ in range(125)])
    f.start(bias_g + rng.normal(0, 0.002, (125, 3)).mean(axis=0), still.mean(axis=0), p[2])
    origin, errors, k = p.copy(), [], 0
    offset = np.array([-0.09, 0, 0.08])
    for target in waypoints[1:]:
        while np.linalg.norm(target - p) > 0.15:
            to = target - p
            wanted = to / np.linalg.norm(to) * min(speed, 1.2 * np.linalg.norm(to))
            acc = np.clip(2.5 * (wanted - v), -2, 2)
            yaw = 0.15 * math.sin(k * dt)
            lean = np.array([-acc[1] / 9.8, acc[0] / 9.8, 0])  # tilts to accelerate
            new = exp_so3(lean) @ start_rot @ exp_so3(np.array([0, 0, yaw]))
            w = log_so3(rot.T @ new) / dt
            f.predict(w + bias_g + rng.normal(0, 0.002, 3),
                      rot.T @ (acc - GRAVITY) + bias_a + rng.normal(0, 0.03, 3), dt)
            p, v, rot = p + v * dt + acc * dt * dt / 2, v + acc * dt, new
            k += 1
            if k % int(round(1 / lidar_hz / dt)) == 0:
                grid = cast(p + rot @ offset, rot, solid, rng)
                f.cloud(grid)
                est = origin + start_rot @ f.p
                est[2] = f.p[2]
                errors.append([*(est - p), np.linalg.norm(log_so3((start_rot @ f.R).T @ rot))])
    return np.array(errors), f


OUT = [np.array(w, dtype=float) for w in (
    (21.8, 0, 0.85), (21.8, 0, 4.6), (19.2, -3.4, 3.4), (17.8, -4.0, 3.4), (15.9, -3.8, 3.4),
    (15.9, -3.8, 0.7), (9.0, -3.5, 2.3), (5.0, -2.5, 2.3), (2.5, 0.0, 1.7), (1.3, 0.0, 0.95))]


def test_through_the_course():
    errors, f = fly(OUT)
    assert np.abs(errors[:, :3]).max() < 0.10
    assert errors[:, 3].max() < math.radians(1.5)
    assert f.matched > 0.6


def test_still_keeps_the_place():
    f, rng = LidarInertial(), np.random.default_rng(2)
    f.start(np.zeros(3), -GRAVITY, 0.85)
    for k in range(125 * 20):
        g = rng.normal(0, 0.002, 3) + 0.003
        f.predict(g, -GRAVITY + [0.05, -0.04, 0.03] + rng.normal(0, 0.03, 3), 0.008)
        if k % 5 == 0:
            f.still(g)
    assert np.linalg.norm(f.p - [0, 0, 0.85]) < 0.03
    assert np.abs(f.bg - 0.003).max() < 0.002


def test_recovers_from_a_knock():
    """The accelerometer misses a landing impact: the filter believes it still falls."""
    rng, solid, rot = np.random.default_rng(3), boxes(), np.diag([-1.0, -1.0, 1.0])
    f, offset, at = LidarInertial(), np.array([-0.09, 0, 0.08]), np.array([21.8, 0, 0.85])
    f.start(np.zeros(3), -GRAVITY, 0.85)
    for k in range(250):
        acc = -GRAVITY + rng.normal(0, 0.03, 3)
        f.predict(rng.normal(0, 0.002, 3), acc, 0.008)
        if k == 100:
            f.v[2] = -0.25  # still the speed before the impact
        if k % 25 == 0:
            grid = cast(at + rot @ offset, rot, solid, rng)
            f.cloud(grid)
    assert np.linalg.norm(f.p - [0, 0, 0.85]) < 0.02 and np.linalg.norm(f.v) < 0.03
