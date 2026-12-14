"""Odometry from the drone's own sensors: IMU + 3D lidar (lidar_inertial), nothing from Gazebo.

  in    /quadcopter/imu            gyroscope and accelerometer, 250 Hz, noise and bias
        /quadcopter/lidar/points
        /quadcopter/enable         the drone's own motor command: motors off = it stands still
  out   /quadcopter/odom_est       pose in quadcopter/odom, speed in the body frame
        TF quadcopter/odom -> base_footprint -> base_link
        (map -> quadcopter/odom comes from slam_toolbox or AMCL, as for any robot)

quadcopter/odom is the start: x = y = yaw = 0 there, z = height above the floor. Nothing is
published before the sensors have been read at rest for a second and the lidar has seen the floor.

A cloud arrives some 50 ms after it was taken. The filter goes back to that moment, corrects
the state there, and repeats the IMU samples that came after it.
"""

import bisect
import math

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool

from drone_navigation.common import LidarGate, cloud_xyz
from drone_navigation.lidar_inertial import LidarInertial, level_attitude
from drone_navigation.lidar_odom import floor_height
from drone_navigation.odom_tf import OdomTf


def quat_from_matrix(r):
    w = 0.5 * math.sqrt(max(0.0, 1.0 + r[0, 0] + r[1, 1] + r[2, 2]))
    if w > 0.1:
        return ((r[2, 1] - r[1, 2]) / (4 * w), (r[0, 2] - r[2, 0]) / (4 * w),
                (r[1, 0] - r[0, 1]) / (4 * w), w)
    x = 0.5 * math.sqrt(max(0.0, 1.0 + r[0, 0] - r[1, 1] - r[2, 2]))  # yaw near 180 deg
    y = 0.5 * math.sqrt(max(0.0, 1.0 - r[0, 0] + r[1, 1] - r[2, 2]))
    z = 0.5 * math.sqrt(max(0.0, 1.0 - r[0, 0] - r[1, 1] + r[2, 2]))
    k = int(np.argmax([x, y, z]))
    if k == 0:
        y, z = (r[0, 1] + r[1, 0]) / (4 * x), (r[0, 2] + r[2, 0]) / (4 * x)
        w = (r[2, 1] - r[1, 2]) / (4 * x)
    elif k == 1:
        x, z = (r[0, 1] + r[1, 0]) / (4 * y), (r[1, 2] + r[2, 1]) / (4 * y)
        w = (r[0, 2] - r[2, 0]) / (4 * y)
    else:
        x, y = (r[0, 2] + r[2, 0]) / (4 * z), (r[1, 2] + r[2, 1]) / (4 * z)
        w = (r[1, 0] - r[0, 1]) / (4 * z)
    return x, y, z, w


def organised(msg):
    """PointCloud2 -> rings x columns x 3, NaN where the ray hit nothing."""
    f = {x.name: x.offset for x in msg.fields}
    raw = np.frombuffer(bytes(msg.data), dtype=np.uint8).reshape(-1, msg.point_step)
    xyz = np.stack([raw[:, f[k]:f[k] + 4].copy().view("<f4").ravel() for k in "xyz"], axis=1)
    xyz = xyz.astype(float)
    xyz[~np.isfinite(xyz).all(axis=1)] = np.nan
    return xyz.reshape(msg.height, msg.width, 3)


class InertialOdom(OdomTf):
    def __init__(self):
        super().__init__(subscribe=False)
        p = self.declare_parameter
        p("cloud_topic", "/quadcopter/lidar/points")
        p("imu_topic", "/quadcopter/imu")
        p("enable_topic", "/quadcopter/enable")
        p("estimate_topic", "/quadcopter/odom_est")
        p("lidar_offset", [-0.09, 0.0, 0.08])  # lidar_link in base_link
        self.offset = np.array(self.get_parameter("lidar_offset").value)
        self.filter = LidarInertial(lidar_offset=self.offset)
        self.rest = []  # samples at rest, before the start
        self.running = False
        self.motors = False
        self.times, self.history = [], []  # sample times; (gyro, acc, still, state after it)
        self.waiting = None  # cloud newer than the last IMU sample
        self.half = None
        self.lost_since = None
        name = lambda n: self.get_parameter(n).value  # noqa: E731
        self.pub = self.create_publisher(Odometry, name("estimate_topic"), 20)
        self.create_subscription(Bool, name("enable_topic"), self.on_enable, 10)
        self.create_subscription(Imu, name("imu_topic"), self.on_imu, QoSProfile(
            depth=200, reliability=ReliabilityPolicy.RELIABLE))
        self.gate = LidarGate(self, self.on_cloud, lambda on: self.get_logger().info(
            "Lidar back on" if on else "Lidar paused: IMU only"))

    @staticmethod
    def seconds(stamp):
        return stamp.sec + stamp.nanosec * 1e-9

    def on_enable(self, msg):
        self.motors = msg.data

    # --------------------------------------------------------------------- IMU
    def on_imu(self, msg):
        t = self.seconds(msg.header.stamp)
        w, a = msg.angular_velocity, msg.linear_acceleration
        # 250 Hz for the flight controller, half of it is enough here: mean of two samples
        sample = np.array([w.x, w.y, w.z, a.x, a.y, a.z])
        if self.half is None:
            self.half = sample
            return
        sample, self.half = 0.5 * (sample + self.half), None
        gyro, acc = sample[:3], sample[3:]
        if not self.running:
            self.rest.append((t, gyro, acc))
            self.rest = self.rest[-125:]
            return
        dt = t - self.times[-1]
        if dt <= 0.0:
            return
        self.step(t, dt, gyro, acc, not self.motors)
        if self.waiting is not None:
            cloud, self.waiting = self.waiting, None
            self.on_cloud(cloud)
        if len(self.times) > 250:
            del self.times[:100], self.history[:100]
        self.publish(msg.header.stamp, gyro)

    def step(self, t, dt, gyro, acc, still):
        f = self.filter
        f.predict(gyro, acc, dt)
        if still and len(self.times) % 5 == 0:
            f.still(gyro)
        self.times.append(t)
        self.history.append((gyro, acc, still, f.state()))

    # ------------------------------------------------------------------- lidar
    def on_cloud(self, msg):
        t = self.seconds(msg.header.stamp)
        if not self.running:
            self.start(msg, t)
            return
        if t > self.times[-1] + 1e-6:
            self.waiting = msg
            return
        k = bisect.bisect_right(self.times, t + 1e-6) - 1
        if k < 0:
            return  # too old
        f, after = self.filter, self.history[k + 1:]
        after_times = self.times[k + 1:]
        f.restore(self.history[k][3])
        begin = self.times[k]
        if after and t - begin > 1e-4:
            f.predict(after[0][0], after[0][1], t - begin)
            begin = t
        grid = organised(msg)
        self.use(grid)
        del self.times[k + 1:], self.history[k + 1:]
        if not after:
            self.history[k] = (*self.history[k][:3], f.state())
        for u, (gyro, acc, still, _) in zip(after_times, after):
            self.step(u, u - begin, gyro, acc, still)
            begin = u

    def use(self, grid):
        matched = self.filter.cloud(grid)
        now = self.get_clock().now().nanoseconds * 1e-9
        if matched > 0.3:
            self.lost_since = None
        elif self.lost_since is None:
            self.lost_since = now
        elif now - self.lost_since > 1.0:
            self.get_logger().warning(
                f"The lidar matches only {100 * matched:.0f} % of its points: IMU almost alone",
                throttle_duration_sec=2.0)

    def start(self, msg, t):
        if len(self.rest) < 125 or self.motors:
            return
        gyro = np.array([r[1] for r in self.rest])
        acc = np.array([r[2] for r in self.rest])
        if gyro.std(axis=0).max() > 0.01 or acc.std(axis=0).max() > 0.15:
            return  # still settling
        level = level_attitude(acc.mean(axis=0))
        height = floor_height((cloud_xyz(msg) + self.offset) @ level.T)
        if height is None:
            self.get_logger().warning("The lidar does not see the floor", throttle_duration_sec=2.0)
            return
        self.filter.start(gyro.mean(axis=0), acc.mean(axis=0), height)
        self.times, self.history = [t], [(gyro[-1], acc[-1], True, self.filter.state())]
        self.use(organised(msg))
        self.history[0] = (*self.history[0][:3], self.filter.state())
        self.running = True
        late = [r for r in self.rest if r[0] > t + 1e-6]
        for u, g, a in late:
            self.step(u, u - self.times[-1], g, a, True)
        self.get_logger().info(f"Floor found: the drone is {height:.2f} m above it. Position from "
                               "the IMU and the lidar, starting from zero")

    # ------------------------------------------------------------------ output
    def publish(self, stamp, gyro):
        f, msg = self.filter, Odometry()
        msg.header.stamp = stamp
        msg.header.frame_id, msg.child_frame_id = self.odom_frame, self.base
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        p.x, p.y, p.z = (float(v) for v in f.p)
        q.x, q.y, q.z, q.w = (float(v) for v in quat_from_matrix(f.R))
        v, w = msg.twist.twist.linear, msg.twist.twist.angular
        v.x, v.y, v.z = (float(x) for x in f.R.T @ f.v)
        w.x, w.y, w.z = (float(x) for x in gyro - f.bg)
        self.pub.publish(msg)
        self.on_odom(msg)  # TF


def main(args=None):
    rclpy.init(args=args)
    node = InertialOdom()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
