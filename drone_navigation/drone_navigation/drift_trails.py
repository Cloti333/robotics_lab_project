"""Shows in RViz what the map changes in the position of the drone. Only draws.

Two trails of the drone, both in the map frame and both from its own estimates:
  /quadcopter/trail/odometry    odom -> base_link alone: where the drone would believe to be
                                without a map (the two frames start at the same point)
  /quadcopter/trail/corrected   map -> base_link: the same, moved by slam_toolbox or AMCL
  /quadcopter/trail/drift       text above the drone: distance between the two right now
The corrected trail keeps what the drone believed at each moment, so a correction is a step.
The distance is the correction that the map asks for. It is the drift of the odometry only as far
as the map is exact: course_referee prints the real error of both.
"""

import math

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker

from drone_navigation.common import yaw_of_quat


def apply(correction, p):
    """correction: x, y, yaw of map -> odom; p: position in odom. Returns it in map."""
    x, y, yaw = correction
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([x + c * p[0] - s * p[1], y + s * p[0] + c * p[1], p[2]])


class Trail:
    """A Path that grows by one pose every `step` metres."""

    def __init__(self, node, topic, frame="map", step=0.05):
        self.step, self.last, self.changed = step, None, False
        self.path = Path()
        self.path.header.frame_id = frame
        self.pub = node.create_publisher(
            Path, topic, QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def add(self, p, stamp):
        if self.last is not None and np.linalg.norm(p - self.last) < self.step:
            return
        self.last, self.changed = np.array(p), True
        pose = PoseStamped()
        pose.header.frame_id, pose.header.stamp = self.path.header.frame_id, stamp
        pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = map(float, p)
        pose.pose.orientation.w = 1.0
        self.path.poses.append(pose)

    def publish(self, stamp):
        if self.changed:
            self.changed = False
            self.path.header.stamp = stamp
            self.pub.publish(self.path)


class DriftTrails(Node):
    def __init__(self):
        super().__init__("drift_trails")
        self.ns = self.declare_parameter("namespace", "quadcopter").value
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.odometry = Trail(self, f"/{self.ns}/trail/odometry")
        self.corrected = Trail(self, f"/{self.ns}/trail/corrected")
        self.text = self.create_publisher(Marker, f"/{self.ns}/trail/drift", 1)
        self.ticks = 0
        self.create_timer(0.1, self.sample)

    def sample(self):
        odom, base = f"{self.ns}/odom", f"{self.ns}/base_link"
        try:
            # Both at the latest time they have in common
            stamp = self.tf.lookup_transform("map", base, Time()).header.stamp
            m = self.tf.lookup_transform("map", odom, Time.from_msg(stamp)).transform
            b = self.tf.lookup_transform(odom, base, Time.from_msg(stamp)).transform.translation
        except TransformException:
            return
        raw = np.array([b.x, b.y, b.z])
        yaw = yaw_of_quat(m.rotation.x, m.rotation.y, m.rotation.z, m.rotation.w)
        fixed = apply((m.translation.x, m.translation.y, yaw), raw)
        self.odometry.add(raw, stamp)
        self.corrected.add(fixed, stamp)
        self.ticks += 1
        if self.ticks % 5:
            return
        self.odometry.publish(stamp)
        self.corrected.publish(stamp)
        text = Marker()
        text.header.frame_id = "map"
        text.ns, text.type, text.action = "drift", Marker.TEXT_VIEW_FACING, Marker.ADD
        text.pose.position.x, text.pose.position.y = float(fixed[0]), float(fixed[1])
        text.pose.position.z = float(fixed[2]) + 0.6
        text.pose.orientation.w = 1.0
        text.scale.z = 0.35
        text.color.r = text.color.g = text.color.b = text.color.a = 1.0
        text.text = "map correction {:.0f} cm, {:.1f} deg".format(
            100 * np.linalg.norm(fixed - raw), math.degrees(yaw))
        self.text.publish(text)


def main(args=None):
    rclpy.init(args=args)
    try:
        rclpy.spin(DriftTrails())
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
