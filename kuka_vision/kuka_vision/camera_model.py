"""Pinhole model of the fixed Gazebo RGB-D camera.

Gazebo camera axes: +X forward (optical axis), +Y left, +Z up. Image u grows to the
right and v grows down. The camera pose in the world is (x, y, z, roll=0, pitch, yaw),
the same convention as the <pose> of the sensor in the SDF world. Fortress depth images
contain the axial depth along +X in meters (32FC1).
"""

import math

import numpy as np


class CameraModel:
    def __init__(self, x, y, z, pitch, yaw, horizontal_fov):
        self.position = np.array([x, y, z], dtype=np.float64)
        self.horizontal_fov = float(horizontal_fov)
        cp, sp = math.cos(pitch), math.sin(pitch)
        cy, sy = math.cos(yaw), math.sin(yaw)
        rot_yaw = np.array([[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]])
        rot_pitch = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]])
        # Camera-to-world rotation (intrinsic yaw then pitch, as in SDF poses).
        self.rotation = rot_yaw @ rot_pitch

    def focal_length(self, width):
        return width / (2.0 * math.tan(self.horizontal_fov / 2.0))

    def camera_rays(self, u, v, width, height):
        """Unnormalized camera-frame rays (forward component = 1) for pixel coordinates."""
        f = self.focal_length(width)
        u = np.asarray(u, dtype=np.float64)
        v = np.asarray(v, dtype=np.float64)
        return np.stack(
            [np.ones_like(u), -(u - width / 2.0) / f, -(v - height / 2.0) / f], axis=-1
        )

    def pixels_to_world(self, u, v, depth, width, height):
        """Back-project pixels with axial depth to world points, shape (..., 3)."""
        rays = self.camera_rays(u, v, width, height) * np.asarray(depth)[..., None]
        return rays @ self.rotation.T + self.position

    def pixel_on_plane(self, u, v, width, height, plane_z):
        """Intersect the ray through (u, v) with the horizontal plane z = plane_z."""
        ray = self.camera_rays(u, v, width, height) @ self.rotation.T
        if abs(ray[2]) < 1e-9:
            return None
        scale = (plane_z - self.position[2]) / ray[2]
        if scale <= 0.0:
            return None
        return self.position + scale * ray

    def world_to_pixel(self, point, width, height):
        """Project a world point to pixel coordinates (for debug overlays)."""
        p = self.rotation.T @ (np.asarray(point, dtype=np.float64) - self.position)
        if p[0] <= 1e-6:
            return None
        f = self.focal_length(width)
        return (width / 2.0 - f * p[1] / p[0], height / 2.0 - f * p[2] / p[0])


def declare_camera_parameters(node):
    node.declare_parameter("camera_x", 3.5)
    node.declare_parameter("camera_y", 0.0)
    node.declare_parameter("camera_z", 1.5)
    node.declare_parameter("camera_pitch", 0.4)
    node.declare_parameter("camera_yaw", math.pi)
    node.declare_parameter("horizontal_fov", 1.2)


def camera_from_parameters(node):
    value = lambda name: float(node.get_parameter(name).value)  # noqa: E731
    return CameraModel(
        value("camera_x"),
        value("camera_y"),
        value("camera_z"),
        value("camera_pitch"),
        value("camera_yaw"),
        value("horizontal_fov"),
    )


def depth_to_meters(depth):
    depth = np.asarray(depth)
    if depth.ndim == 3:
        depth = depth[:, :, 0]
    if depth.dtype == np.uint16:
        return depth.astype(np.float32) * 0.001
    return depth.astype(np.float32)
