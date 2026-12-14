"""Where is the drone? From its IMU and its 3D lidar only (no simulator data).

Error-state Kalman filter, the same idea as FAST-LIO, small enough for 5-10 clouds a second:

  predict  every IMU sample: the gyroscope turns the attitude, the accelerometer (gravity
           removed) changes the velocity, the velocity moves the position. Alone it drifts by
           metres in seconds, because of noise and of the sensor biases.
  update   every lidar cloud: each point should lie on the surface that the earlier clouds
           saw there (point-to-plane distance to the local map). This corrects position,
           velocity and attitude, and also teaches the filter the two biases.
  floor    the floor in the cloud gives the height above it and the true vertical
  still    motors off: the velocity and the rotation rate are zero

State: position p, velocity v, attitude R (body -> odom), gyroscope bias bg, accelerometer bias
ba. The errors are (dp, dv, dtheta, dbg, dba), dtheta in the body frame.
No ROS here: tested in test/test_lidar_inertial.py with ray casting in the obstacle course.
"""

import numpy as np
from scipy.spatial import cKDTree

GRAVITY = np.array([0.0, 0.0, -9.8])


def skew(v):
    return np.array([[0.0, -v[2], v[1]], [v[2], 0.0, -v[0]], [-v[1], v[0], 0.0]])


def exp_so3(w):
    angle = float(np.sqrt(w @ w))
    k = skew(w)
    if angle < 1e-6:
        return np.eye(3) + k + 0.5 * k @ k
    return np.eye(3) + np.sin(angle) / angle * k + (1 - np.cos(angle)) / angle ** 2 * k @ k


def log_so3(r):
    c = np.clip((np.trace(r) - 1) / 2, -1.0, 1.0)
    angle = np.arccos(c)
    v = np.array([r[2, 1] - r[1, 2], r[0, 2] - r[2, 0], r[1, 0] - r[0, 1]])
    return 0.5 * v if angle < 1e-6 else angle / (2 * np.sin(angle)) * v


def level_attitude(acc):
    """Roll and pitch of a body at rest, from the direction of gravity; yaw 0."""
    roll = np.arctan2(acc[1], acc[2])
    pitch = np.arctan2(-acc[0], np.hypot(acc[1], acc[2]))
    cr, sr, cp, sp = np.cos(roll), np.sin(roll), np.cos(pitch), np.sin(pitch)
    return np.array([[cp, sp * sr, sp * cr], [0, cr, -sr], [-sp, cp * sr, cp * cr]])


def planar_points(grid, step=3, tolerance=0.04, max_gap=2.5):
    """Points of an organised cloud (rings x columns x 3, NaN where nothing was hit) that lie
    on a flat surface, with its normal (towards the sensor)."""
    with np.errstate(invalid="ignore"):
        left, right = np.roll(grid, step, axis=1), np.roll(grid, -step, axis=1)
        down, up = np.full_like(grid, np.nan), np.full_like(grid, np.nan)
        down[1:], up[:-1] = grid[:-1], grid[1:]
        # the first and the last ring use themselves as the missing neighbour
        down[0], up[-1] = grid[0], grid[-1]
        along, across = right - left, up - down
        n = np.cross(along, across)
        n /= np.linalg.norm(n, axis=2, keepdims=True)
        ok = np.isfinite(n).all(axis=2)
        for q in (left, right, down, up):
            ok &= np.abs(np.sum(n * (q - grid), axis=2)) < tolerance
            ok &= np.linalg.norm(q - grid, axis=2) < max_gap
        n *= -np.sign(np.sum(n * grid, axis=2, keepdims=True))
    return grid[ok], n[ok]


def fit_floor(points, normals, rot, height=None, radius=8.0):
    """Plane through the floor: the lowest surface that faces up. points, normals: flat points
    of the cloud in the body frame (planar_points); rot: estimated attitude; height: of the body
    above the floor, if known. Returns (height, normal in the body frame) or None."""
    level = points @ rot.T
    far = np.hypot(level[:, 0], level[:, 1])
    ok = (normals @ rot[2] > 0.95) & (far < radius) & (level[:, 2] < 0)  # not a ring on a wall
    if np.sum(ok) < 80:
        return None
    level, far = level[ok], far[ok]
    lowest = np.percentile(level[:, 2], 5)
    if height is not None and abs(lowest + height) > 0.6:
        return None  # the top of a table or of a pile
    ok = np.abs(level[:, 2] - lowest) < 0.06 + 0.02 * far
    for limit in (0.06, 0.03):
        if np.sum(ok) < 80 or np.ptp(level[ok], axis=0)[:2].min() < 2.0:
            return None  # too small a patch to tell its slope
        a = np.column_stack([level[ok, :2], np.ones(np.sum(ok))])
        sx, sy, c = np.linalg.lstsq(a, level[ok, 2], rcond=None)[0]
        ok = np.abs(level @ [-sx, -sy, 1.0] - c) < limit
    n = np.array([-sx, -sy, 1.0]) / np.sqrt(1 + sx * sx + sy * sy)
    return -c * n[2], n @ rot


class LocalMap:
    """Surface points with normals, in the odom frame."""

    def __init__(self, spacing=0.2, radius=22.0):
        self.spacing, self.radius = spacing, radius
        self.points, self.normals = np.zeros((0, 3)), np.zeros((0, 3))
        self.tree = None

    def add(self, points, normals, center):
        if self.tree is not None and len(points):  # only what is not there yet
            d, i = self.tree.query(points, distance_upper_bound=self.spacing)
            known = np.isfinite(d)
            known[known] = np.sum(normals[known] * self.normals[i[known]], axis=1) > 0.8
            points, normals = points[~known], normals[~known]
        if len(points):  # one per cell
            cells = np.floor(points / (0.5 * self.spacing)).astype(np.int64)
            _, first = np.unique(cells @ np.array([1, 100003, 10000600009]), return_index=True)
            points, normals = points[first], normals[first]
        keep = np.linalg.norm(self.points - center, axis=1) < self.radius
        self.points = np.vstack([self.points[keep], points])
        self.normals = np.vstack([self.normals[keep], normals])
        self.tree = cKDTree(self.points)

    def match(self, points, normals, max_distance=1.0, count=5):
        """The surface next to each point: mean of the nearest map points that face the same way
        (a single one has the noise of its own normal)."""
        d, i = self.tree.query(points, k=count, distance_upper_bound=max_distance)
        near = np.isfinite(d)
        i = np.where(near, i, 0)
        same = near & (np.einsum("ijk,ik->ij", self.normals[i], normals) > 0.9)
        # and on the same plane as the nearest of them, not on a parallel one
        first = np.argmax(same, axis=1)
        rows = np.arange(len(points))
        p0, n0 = self.points[i[rows, first]], self.normals[i[rows, first]]
        same &= np.abs(np.einsum("ijk,ik->ij", self.points[i] - p0[:, None], n0)) < 0.12
        ok = same.any(axis=1)
        w = same[ok][..., None] / same[ok].sum(axis=1)[:, None, None]
        n = np.sum(self.normals[i[ok]] * w, axis=1)
        return ok, np.sum(self.points[i[ok]] * w, axis=1), n / np.linalg.norm(n, axis=1, keepdims=True)


class LidarInertial:
    def __init__(self, gyro_noise=0.003, acc_noise=0.05, gyro_walk=2e-5, acc_walk=3e-4,
                 point_sigma=0.2, max_points=1500, lidar_offset=(-0.09, 0.0, 0.08)):
        self.noise = np.repeat([0.0, acc_noise, gyro_noise, gyro_walk, acc_walk], 3)
        self.point_sigma, self.max_points = point_sigma, max_points
        self.offset = np.array(lidar_offset, dtype=float)
        self.p, self.v, self.R = np.zeros(3), np.zeros(3), np.eye(3)
        self.bg, self.ba = np.zeros(3), np.zeros(3)
        self.P = np.diag(np.repeat([1e-6, 1e-4, 1e-2, 1e-4, 1e-2], 3) ** 1.0)
        self.map = LocalMap()
        self.last_key = None
        self.last_acc, self.acc_range = -GRAVITY, 30.0  # m/s^2; full thrust gives 29
        self.matched = 0.0  # share of the last cloud's points that found their surface
        self.rng = np.random.default_rng(0)

    def start(self, gyro, acc, z):
        """From the mean of the samples of a drone at rest. x = y = yaw = 0: that is where its
        own frame is."""
        self.R = level_attitude(acc)
        self.bg = np.array(gyro, dtype=float)
        self.p = np.array([0.0, 0.0, z])
        # tilt: an accelerometer bias of 0.1 m/s^2 is 0.01 rad. Yaw is exact by definition.
        self.P = np.diag(np.array([1e-4] * 2 + [4e-4] + [1e-4] * 3 + [2e-4, 2e-4, 1e-8]
                                  + [1e-6] * 3 + [1e-2] * 3))

    # ------------------------------------------------------------------- state
    def state(self):
        return (self.p.copy(), self.v.copy(), self.R.copy(), self.bg.copy(), self.ba.copy(),
                self.P.copy())

    def restore(self, state):
        self.p, self.v, self.R, self.bg, self.ba, self.P = (a.copy() for a in state)

    def apply(self, d):
        self.p = self.p + d[0:3]
        self.v = self.v + d[3:6]
        self.R = self.R @ exp_so3(d[6:9])
        self.bg = self.bg + d[9:12]
        self.ba = self.ba + d[12:15]

    # ------------------------------------------------------------------ filter
    def predict(self, gyro, acc, dt):
        # A knock: the sample stands for 2 ms, not for the whole dt. Out of range, speed unknown.
        knock = acc @ acc > self.acc_range ** 2
        if knock:
            acc = self.last_acc
            self.P[[3, 4, 5], [3, 4, 5]] += 0.3 ** 2
        self.last_acc = acc
        w, a = gyro - self.bg, acc - self.ba
        world = self.R @ a + GRAVITY
        f = np.eye(15)
        f[0:3, 3:6] = np.eye(3) * dt
        f[3:6, 6:9] = -self.R @ skew(a) * dt
        f[3:6, 12:15] = -self.R * dt
        f[6:9, 6:9] = np.eye(3) - skew(w) * dt
        f[6:9, 9:12] = -np.eye(3) * dt
        self.p = self.p + self.v * dt + 0.5 * world * dt * dt
        self.v = self.v + world * dt
        self.R = self.R @ exp_so3(w * dt)
        self.P = f @ self.P @ f.T
        q = self.noise ** 2
        self.P[np.diag_indices(15)] += np.concatenate([q[:3], q[3:9] * dt * dt, q[9:] * dt])

    def correct(self, h, residual, sigma):
        """Linear measurement: residual = measured - expected, h its derivative."""
        s = h @ self.P @ h.T + np.eye(len(h)) * sigma ** 2
        k = np.linalg.solve(s, h @ self.P).T
        self.apply(k @ residual)
        self.P = (np.eye(15) - k @ h) @ self.P
        self.P = 0.5 * (self.P + self.P.T)

    def still(self, gyro):
        h = np.zeros((6, 15))
        h[0:3, 3:6] = h[3:6, 9:12] = np.eye(3)
        self.correct(h, np.concatenate([-self.v, gyro - self.bg]), 0.01)  # 1 cm/s, 0.01 rad/s

    def floor(self, height, normal, sigma=0.005, tilt_sigma=0.004):
        """The floor of a building is level: its plane gives the height and the true vertical.
        Without it the accelerometer bias at the start (0.05 m/s^2 = 0.3 deg) tilts the whole
        local map. normal: of the floor, in the body frame."""
        # A clear contradiction: something happened that the IMU missed, such as the touchdown
        # (shorter than the time between two samples). Then the speed is not known any more.
        if abs(height - self.p[2]) > 4.0 * np.sqrt(self.P[2, 2] + sigma ** 2):
            self.P[2, 2] += 0.1 ** 2
            self.P[[3, 4, 5], [3, 4, 5]] += 0.3 ** 2
        up = self.R[2]  # the vertical as the filter believes it, in the body frame
        h = np.zeros((4, 15))
        h[0, 2] = 1.0 / sigma
        h[1:4, 6:9] = skew(up) / tilt_sigma
        self.correct(h, np.concatenate([[(height - self.p[2]) / sigma], (normal - up) / tilt_sigma]), 1.0)

    def cloud(self, grid, iterations=5):
        """grid: organised cloud in the lidar frame. Returns the share of matched points."""
        points, normals = planar_points(grid)
        points = points + self.offset  # lidar -> body (no rotation between them)
        self.ground = fit_floor(points, normals, self.R, self.p[2])
        if self.ground is not None:
            self.floor(*self.ground)
        if self.map.tree is None:
            self.keyframe(points, normals)
            return 1.0
        if len(points) < 100:
            self.matched = 0.0
            return 0.0
        some = points, normals
        if len(points) > self.max_points:
            pick = self.rng.choice(len(points), self.max_points, replace=False)
            some = points[pick], normals[pick]
        q, n = some
        prior = self.state()
        info0 = np.linalg.inv(self.P)
        for k in range(iterations):
            ok, m, nm = self.map.match(q @ self.R.T + self.p, n @ self.R.T)
            self.matched = float(np.mean(ok))
            if np.sum(ok) < 60:
                self.restore(prior)
                return self.matched
            body = q[ok]
            r = np.sum(nm * (body @ self.R.T + self.p - m), axis=1)
            scale = max(0.03, 1.5 * float(np.median(np.abs(r))))
            weight = 1.0 / (1.0 + (r / scale) ** 2) / self.point_sigma ** 2
            h = np.hstack([nm, np.cross(body, nm @ self.R)])
            hw = h * weight[:, None]
            info = info0.copy()
            at = np.ix_([0, 1, 2, 6, 7, 8], [0, 1, 2, 6, 7, 8])
            info[at] += hw.T @ h
            away = np.concatenate([self.p - prior[0], self.v - prior[1],
                                   log_so3(prior[2].T @ self.R), self.bg - prior[3],
                                   self.ba - prior[4]])
            g = info0 @ away
            g[[0, 1, 2, 6, 7, 8]] += hw.T @ r
            cov = np.linalg.inv(info)
            d = -cov @ g
            self.apply(d)
            if np.linalg.norm(d[:3]) < 1e-3 and np.linalg.norm(d[6:9]) < 2e-4:
                break
        self.P = 0.5 * (cov + cov.T)
        moved = np.linalg.norm(self.p - self.last_key[0])
        turned = np.linalg.norm(log_so3(self.last_key[1].T @ self.R))
        if moved > 0.4 or turned > 0.2 or (self.matched < 0.7 and moved > 0.1):
            self.keyframe(points, normals)
        return self.matched

    def keyframe(self, points, normals):
        self.map.add(points @ self.R.T + self.p, normals @ self.R.T, self.p)
        self.last_key = (self.p.copy(), self.R.copy())
