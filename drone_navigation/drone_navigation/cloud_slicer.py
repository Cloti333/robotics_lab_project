"""3D lidar point cloud -> horizontal 2D scans for SLAM, AMCL and the Nav2 costmaps.

The points are moved to the odom frame (so the drone's tilt does not matter) and the
ones inside a height band are projected on the horizontal plane around the drone:
per 1 deg sector the nearest point gives the range. Two scans, both in the
yaw-only <ns>/base_footprint frame:

  /quadcopter/scan       fixed band [slam_min_z, slam_max_z] (world z): the map
                         slam_toolbox builds and AMCL matches against. The band is
                         fixed, so the map is the same whatever height the drone
                         flies at (16 rings from -45 deg reach it at a few metres).
  /quadcopter/nav_scan   band of the active flight layer (z +- band_half), for the
                         Nav2 obstacle layers. The mission sets the layer height on
                         /quadcopter/active_layer (std_msgs/Float64).

Points closer than self_radius (propellers) are dropped.
"""

import math

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan, PointCloud2
from std_msgs.msg import Float64
from tf2_ros import Buffer, TransformException, TransformListener

from drone_navigation.common import cloud_xyz, lookup_near, transform_to_rt, yaw_of_quat


def slice_to_ranges(points, center_xy, yaw, z_min, z_max, beams, range_min, range_max,
                    self_radius):
    """Nearest horizontal range per angular sector (angles in the yaw frame, from -pi)."""
    ranges = np.full(beams, np.inf, dtype=np.float32)
    if len(points) == 0:
        return ranges
    band = points[(points[:, 2] >= z_min) & (points[:, 2] <= z_max)]
    if len(band) == 0:
        return ranges
    dx = band[:, 0] - center_xy[0]
    dy = band[:, 1] - center_xy[1]
    dist = np.hypot(dx, dy)
    keep = (dist >= max(range_min, self_radius)) & (dist <= range_max)
    if not np.any(keep):
        return ranges
    angle = np.arctan2(dy[keep], dx[keep]) - yaw
    angle = (angle + math.pi) % (2.0 * math.pi)  # 0 .. 2pi from -pi
    index = np.minimum((angle / (2.0 * math.pi) * beams).astype(int), beams - 1)
    np.minimum.at(ranges, index, dist[keep].astype(np.float32))
    return ranges


class CloudSlicer(Node):
    def __init__(self):
        super().__init__("cloud_slicer")
        p = self.declare_parameter
        p("cloud_topic", "/quadcopter/lidar/points")
        # Frame of the points; set explicitly because some Fortress releases ignore
        # <ignition_frame_id> and stamp the scoped sensor name.
        p("cloud_frame", "quadcopter/lidar_link")
        p("odom_frame", "quadcopter/odom")
        p("footprint_frame", "quadcopter/base_footprint")
        p("scan_topic", "/quadcopter/scan")
        p("nav_scan_topic", "/quadcopter/nav_scan")
        p("active_layer_topic", "/quadcopter/active_layer")
        p("slam_min_z", 0.4)  # world z (tabletops at 0, floor at -0.8)
        p("slam_max_z", 1.4)
        p("band_half", 0.5)
        p("initial_layer_z", 0.9)
        p("beams", 360)
        p("range_min", 0.3)
        p("range_max", 20.0)
        p("self_radius", 0.45)
        p("max_tf_lag", 0.3)  # s; use the latest TF if the exact stamp is not there
        self.param = lambda n: self.get_parameter(n).value  # noqa: E731

        self.layer_z = float(self.param("initial_layer_z"))
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self, spin_thread=True)
        self.scan_pub = self.create_publisher(LaserScan, self.param("scan_topic"), 10)
        self.nav_pub = self.create_publisher(LaserScan, self.param("nav_scan_topic"), 10)
        self.create_subscription(Float64, self.param("active_layer_topic"), self.on_layer, 10)
        self.create_subscription(PointCloud2, self.param("cloud_topic"), self.on_cloud,
                                 qos_profile_sensor_data)
        self.warned = False
        self.clouds_used = 0
        self.clouds_dropped = 0
        self.create_timer(10.0, self.report)

    def report(self):
        if self.clouds_dropped and not self.clouds_used:
            self.get_logger().warning(f"No point cloud used yet ({self.clouds_dropped} without TF: "
                                      f"{getattr(self, 'last_tf_error', '')})")
        self.clouds_used = self.clouds_dropped = 0

    def on_layer(self, msg):
        if abs(msg.data - self.layer_z) > 1e-3:
            self.get_logger().info(f"Navigation scan band now around z = {msg.data:.2f} m")
        self.layer_z = float(msg.data)

    def on_cloud(self, msg):
        frame = self.param("cloud_frame") or msg.header.frame_id
        odom = self.param("odom_frame")
        stamp = Time.from_msg(msg.header.stamp)
        try:
            lag = float(self.param("max_tf_lag"))
            to_odom = lookup_near(self.tf_buffer, odom, frame, stamp, lag)
            base = lookup_near(self.tf_buffer, odom, self.param("footprint_frame"), stamp, lag)
        except TransformException as exc:
            self.clouds_dropped += 1
            self.last_tf_error = str(exc)
            if not self.warned:
                self.get_logger().warning(f"Waiting for TF ({exc})")
                self.warned = True
            return
        self.clouds_used += 1
        rot, trans = transform_to_rt(to_odom.transform)
        points = cloud_xyz(msg) @ rot.T + trans
        t = base.transform
        center = (t.translation.x, t.translation.y)
        yaw = yaw_of_quat(t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w)
        half = float(self.param("band_half"))
        self.publish(self.scan_pub, msg, points, center, yaw,
                     float(self.param("slam_min_z")), float(self.param("slam_max_z")))
        self.publish(self.nav_pub, msg, points, center, yaw,
                     self.layer_z - half, self.layer_z + half)

    def publish(self, publisher, cloud, points, center, yaw, z_min, z_max):
        beams = int(self.param("beams"))
        scan = LaserScan()
        scan.header.stamp = cloud.header.stamp
        scan.header.frame_id = self.param("footprint_frame")
        scan.angle_min = -math.pi
        scan.angle_increment = 2.0 * math.pi / beams
        scan.angle_max = scan.angle_min + scan.angle_increment * (beams - 1)
        scan.time_increment = 0.0
        scan.scan_time = 0.1
        scan.range_min = float(self.param("range_min"))
        scan.range_max = float(self.param("range_max"))
        scan.ranges = slice_to_ranges(points, center, yaw, z_min, z_max, beams,
                                      scan.range_min, scan.range_max,
                                      float(self.param("self_radius"))).tolist()
        publisher.publish(scan)


def main(args=None):
    rclpy.init(args=args)
    node = CloudSlicer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
