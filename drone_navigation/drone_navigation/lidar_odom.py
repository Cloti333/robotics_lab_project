"""Odometry without a known height (inertial_odom uses its floor_height): odom_tf with z measured by the lidar.

The simulated odometry gives the motion and the attitude (as visual odometry and an IMU
would). Its height is NOT used: the height above the floor is measured with the lidar, as
the lowest dense horizontal surface under the drone. Only the climb since the last cloud comes
from the odometry: 0.1-0.2 s between two clouds, and the landing while the lidar is paused
(LidarGate). The pose starts at (0, 0, yaw 0), since
the drone does not know where it is in the building either, and drifts on purpose (scale_error,
yaw_drift), so slam_toolbox has something to correct.

  /quadcopter/odom_est    nav_msgs/Odometry  x, y, yaw drifting, z = height above the floor
  TF  quadcopter/odom -> base_footprint -> base_link, from the same numbers
Nothing is published until the floor has been measured.
"""

import math
from collections import deque

import numpy as np
import rclpy
from nav_msgs.msg import Odometry

from drone_navigation.common import LidarGate, cloud_xyz, quat_to_matrix, yaw_of_quat
from drone_navigation.odom_tf import OdomTf


def floor_height(points, min_points=30, bin_size=0.05, radius=8.0):
    """Height of the sensor origin above the floor, or None. points: N x 3, levelled (z up),
    relative to the point whose height is wanted."""
    low = points[points[:, 2] < -0.05]
    if len(low) < min_points:
        return None
    # Nothing is below the floor, so it is the lowest well-populated height. Far points
    # suffer most from a tilt error: use the nearby ones if there are enough.
    near = low[np.hypot(low[:, 0], low[:, 1]) < radius]
    if len(near) >= min_points:
        low = near
    bins = np.floor(low[:, 2] / bin_size).astype(int)
    values, counts = np.unique(bins, return_counts=True)
    dense = values[counts >= min_points]
    if len(dense) == 0:
        return None
    z0 = (dense[0] + 0.5) * bin_size
    floor = low[np.abs(low[:, 2] - z0) < 2 * bin_size]
    return -float(np.median(floor[:, 2]))


class SurfaceTracker:
    """Height above the floor when the floor itself is hidden (drone low over a large table).

    The lowest surface in view then jumps from the floor to the tabletop between two clouds.
    The drone cannot move that fast, so the jump is the height of that surface, and it is
    added until the floor is back in view."""

    def __init__(self, max_step=0.25):
        self.max_step = max_step
        self.surface = 0.0
        self.height = None
        self.rate = 0.0  # m per cloud

    def update(self, measured, climb=None):
        """climb: how much the drone has climbed since the last cloud, if known."""
        last = self.height
        if last is not None:
            here = last if climb is None else last + climb
            if abs(measured - here) < self.max_step:
                self.surface = 0.0  # the floor
            elif abs(measured + self.surface - here) >= self.max_step:
                self.surface = (last + self.rate if climb is None else here) - measured
        self.height = measured + self.surface
        self.rate = 0.0 if last is None else self.height - last
        return self.height


class Drift:
    """Integrates the true motion with a scale and a heading error, from (0, 0, 0)."""

    def __init__(self, scale_error, yaw_drift):
        self.scale, self.yaw_drift = 1.0 + scale_error, yaw_drift
        self.last = None
        self.x = self.y = self.yaw_error = 0.0

    def update(self, x, y, yaw):
        if self.last is None:
            self.yaw_start = yaw
        else:
            dx, dy = x - self.last[0], y - self.last[1]
            self.yaw_error += self.yaw_drift * math.hypot(dx, dy)
            a = self.yaw_error - self.yaw_start
            self.x += self.scale * (math.cos(a) * dx - math.sin(a) * dy)
            self.y += self.scale * (math.sin(a) * dx + math.cos(a) * dy)
        self.last = (x, y)
        return self.x, self.y, self.yaw_error - self.yaw_start  # rotation to apply


class LidarOdom(OdomTf):
    def __init__(self):
        super().__init__()
        p = self.declare_parameter
        p("cloud_topic", "/quadcopter/lidar/points")
        p("estimate_topic", "/quadcopter/odom_est")
        p("lidar_offset", [-0.09, 0.0, 0.08])  # lidar_link in base_link
        p("scale_error", 0.0)
        p("yaw_drift", 0.0)  # rad per metre flown
        self.drift = Drift(float(self.get_parameter("scale_error").value),
                           float(self.get_parameter("yaw_drift").value))
        self.offset = np.array(self.get_parameter("lidar_offset").value)
        self.height = None  # at the last cloud
        self.cloud_z = None  # odometry z at the last cloud: only differences are used
        self.tracker = SurfaceTracker()
        self.attitude = deque(maxlen=200)  # (stamp, rotation without yaw, odometry z)
        self.pub = self.create_publisher(Odometry, self.get_parameter("estimate_topic").value, 20)
        self.gate = LidarGate(self, self.on_cloud, lambda on: self.get_logger().info(
            "Lidar back on" if on else "Lidar paused: the height follows the odometry"))

    @staticmethod
    def seconds(stamp):
        return stamp.sec + stamp.nanosec * 1e-9

    def on_cloud(self, msg):
        if not self.attitude:
            return
        t = self.seconds(msg.header.stamp)
        _, rot, z = min(self.attitude, key=lambda a: abs(a[0] - t))
        local = cloud_xyz(msg)
        height = floor_height((local + self.offset) @ rot.T)
        if height is None:
            self.get_logger().warning("The lidar does not see the floor: keeping the last height",
                                      throttle_duration_sec=2.0)
            return
        if self.height is None:
            self.get_logger().info(f"Floor found: the drone is {height:.2f} m above it")
        before = self.tracker.surface
        self.height = self.tracker.update(height, None if self.cloud_z is None else z - self.cloud_z)
        self.cloud_z = z
        if abs(self.tracker.surface - before) > 0.05:
            self.get_logger().info(f"Lowest surface in view: {self.tracker.surface:.2f} m above the floor")

    def on_odom(self, msg):
        q = msg.pose.pose.orientation
        yaw = yaw_of_quat(q.x, q.y, q.z, q.w)
        c, s = math.cos(yaw), math.sin(yaw)
        level = np.array([[c, s, 0.0], [-s, c, 0.0], [0.0, 0.0, 1.0]])
        p = msg.pose.pose.position
        self.attitude.append((self.seconds(msg.header.stamp),
                              level @ quat_to_matrix(q.x, q.y, q.z, q.w), p.z))
        x, y, turn = self.drift.update(p.x, p.y, yaw)
        if self.height is None:
            return
        p.x, p.y, p.z = x, y, self.height + p.z - self.cloud_z
        ct, st = math.cos(turn / 2), math.sin(turn / 2)  # q_z(turn) * q
        q.x, q.y, q.z, q.w = (ct * q.x - st * q.y, ct * q.y + st * q.x,
                              ct * q.z + st * q.w, ct * q.w - st * q.z)
        msg.header.frame_id, msg.child_frame_id = self.odom_frame, self.base
        self.pub.publish(msg)
        super().on_odom(msg)


def main(args=None):
    rclpy.init(args=args)
    node = LidarOdom()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
