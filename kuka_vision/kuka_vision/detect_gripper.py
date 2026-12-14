"""Markerless gripper-center estimation from the fixed RGB-D camera.

The Robotiq visual meshes are neutral gray/black, while the KUKA links are saturated
(orange) and the table and cube are saturated too. The detector:

1. thresholds low-saturation pixels (gray/black) and back-projects them with depth;
2. drops points outside the workspace (floor, background, robot base region);
3. keeps the connected component that reaches farthest from the robot base
   (the end effector is the most distal gray part of the arm);
4. merges the nearby finger blobs, takes the lowest band of points (the finger
   knuckles, since the gripper points down during the pick), and returns the
   midpoint of their xy extent with the height shifted by tip_to_center: this is
   the point between the finger pads, i.e. the grasp center.

A short median filter removes jitter. Output: geometry_msgs/PointStamped in the world
frame on /gripper/position.
"""

import time
from collections import deque

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import PointStamped, PoseStamped
from message_filters import ApproximateTimeSynchronizer, SimpleFilter
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image

from kuka_vision.camera_gate import IMAGE_QOS, CameraGate
from kuka_vision.camera_model import (
    camera_from_parameters,
    declare_camera_parameters,
    depth_to_meters,
)


class GripperDetector(Node):
    def __init__(self):
        super().__init__("gripper_detector")
        self.declare_parameter(
            "image_topic",
            "/overhead_camera/image",
        )
        self.declare_parameter(
            "depth_topic",
            "/overhead_camera/depth_image",
        )
        self.declare_parameter("position_topic", "/gripper/position")
        self.declare_parameter("world_frame", "world")
        declare_camera_parameters(self)
        self.declare_parameter("minimum_blob_area", 8)
        self.declare_parameter("robot_base_x", 0.0)
        self.declare_parameter("robot_base_y", 0.0)
        self.declare_parameter("min_reach", 0.25)  # m from the base axis
        self.declare_parameter("min_height", 0.003)  # m above the table (z = 0)
        self.declare_parameter("tip_band", 0.03)  # m above the lowest gripper point
        # m from the lowest dark pixel to the pad center. Only the black knuckle links
        # pass the color filter (the pads are light gray), and with the gripper open
        # they end ~35 mm above the pad center (~23 mm when closed).
        self.declare_parameter("tip_to_center", -0.035)
        self.declare_parameter("max_saturation", 95)
        self.declare_parameter("min_value", 18)
        # The Robotiq meshes render almost black (V ~ 30); the gray rings on the KUKA
        # links render at V ~ 85-95 and must be rejected, or the wrist ring is taken
        # for the gripper.
        self.declare_parameter("max_value", 60)
        self.declare_parameter("merge_radius", 0.12)  # m, joins finger blobs to the body
        # Pixels on a silhouette edge mix the gripper and the table behind it: their depth
        # puts them on the table and drags the "lowest point" down. Drop pixels whose 3x3
        # neighbourhood spans more than this depth range (m); 0 disables the filter.
        self.declare_parameter("max_depth_jump", 0.0)
        # Edge pixels that took the table's depth land far from the gripper: drop merged
        # points farther than this (m) from the blob's 3D median; 0 disables the filter.
        self.declare_parameter("max_point_spread", 0.2)
        self.declare_parameter("filter_window", 5)
        # Optional moving obstacle to ignore (e.g. the black quadcopter): points within
        # exclude_radius (m, horizontal) of the pose on this topic and below
        # exclude_max_height (m) are dropped. Empty topic = no exclusion. It is the pose that
        # the drone itself reports when it has landed (latched).
        self.declare_parameter("exclude_pose_topic", "")
        self.declare_parameter("exclude_radius", 0.45)
        self.declare_parameter("exclude_max_height", 0.2)

        self.position_topic = self.get_parameter("position_topic").value
        self.world_frame = self.get_parameter("world_frame").value
        self.camera = camera_from_parameters(self)
        p = lambda name: self.get_parameter(name).value  # noqa: E731
        self.minimum_blob_area = int(p("minimum_blob_area"))
        self.base_xy = np.array([float(p("robot_base_x")), float(p("robot_base_y"))])
        self.min_reach = float(p("min_reach"))
        self.min_height = float(p("min_height"))
        self.tip_band = float(p("tip_band"))
        self.tip_to_center = float(p("tip_to_center"))
        self.merge_radius = float(p("merge_radius"))
        self.max_depth_jump = float(p("max_depth_jump"))
        self.max_point_spread = float(p("max_point_spread"))
        self.hsv_low = np.array([0, 0, int(p("min_value"))])
        self.hsv_high = np.array([180, int(p("max_saturation")), int(p("max_value"))])
        self.exclude_radius = float(p("exclude_radius"))
        self.exclude_max_height = float(p("exclude_max_height"))
        self.exclude_xy = None
        if p("exclude_pose_topic"):
            self.create_subscription(
                PoseStamped, p("exclude_pose_topic"), self.on_exclude_pose, QoSProfile(
                    depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                    reliability=ReliabilityPolicy.RELIABLE))

        self.bridge = CvBridge()
        self.publisher = self.create_publisher(PointStamped, self.position_topic, 10)
        self.inputs = [SimpleFilter(), SimpleFilter()]  # RGB, depth
        self.synchronizer = ApproximateTimeSynchronizer(self.inputs, queue_size=10, slop=0.08)
        self.synchronizer.registerCallback(self.image_callback)
        self.position_history = deque(maxlen=max(1, int(p("filter_window"))))
        self.last_pair_time = time.monotonic()
        self.last_detection_time = self.last_pair_time
        self.gate = CameraGate(self, self.subscribe, self.on_camera)
        self.create_timer(5.0, self.report_status)

        self.get_logger().info(
            f"Tracking the gripper from RGB-D; publishing positions on {self.position_topic}"
        )

    def subscribe(self):
        return [self.create_subscription(
                    Image, self.get_parameter(name).value, source.signalMessage, IMAGE_QOS)
                for name, source in zip(("image_topic", "depth_topic"), self.inputs)]

    def on_camera(self, _enabled):
        self.position_history.clear()
        self.last_pair_time = self.last_detection_time = time.monotonic()

    def on_exclude_pose(self, message):
        position = message.pose.position
        self.exclude_xy = np.array([position.x, position.y])

    def image_callback(self, rgb_message, depth_message):
        self.last_pair_time = time.monotonic()
        try:
            rgb = self.bridge.imgmsg_to_cv2(rgb_message, desired_encoding="rgb8")
            depth = self.bridge.imgmsg_to_cv2(depth_message, desired_encoding="passthrough")
        except Exception as exc:
            self.get_logger().error(f"Could not decode RGB-D camera data: {exc}")
            return

        depth = depth_to_meters(depth)
        height, width = rgb.shape[:2]
        if depth.shape != (height, width):
            depth = cv2.resize(depth, (width, height), interpolation=cv2.INTER_NEAREST)

        hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
        mask = cv2.inRange(hsv, self.hsv_low, self.hsv_high)
        kernel = np.ones((3, 3), dtype=np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
        if self.max_depth_jump > 0.0:
            finite_depth = np.nan_to_num(
                depth.astype(np.float32), nan=0.0, posinf=0.0, neginf=0.0
            )
            jump = cv2.dilate(finite_depth, kernel) - cv2.erode(finite_depth, kernel)
            mask[jump > self.max_depth_jump] = 0

        v, u = np.nonzero(mask)
        if len(u) == 0:
            return
        d = depth[v, u]
        finite = np.isfinite(d) & (d > 0.1) & (d < 8.0)
        u, v, d = u[finite], v[finite], d[finite]
        if len(u) == 0:
            return
        points = self.camera.pixels_to_world(u, v, d, width, height)
        reach = np.hypot(points[:, 0] - self.base_xy[0], points[:, 1] - self.base_xy[1])
        keep = (
            (points[:, 2] > self.min_height)
            & (points[:, 2] < 2.5)
            & (np.abs(points[:, 0]) < 2.5)
            & (np.abs(points[:, 1]) < 2.5)
            & (reach > self.min_reach)
        )
        if self.exclude_xy is not None:
            near = np.hypot(points[:, 0] - self.exclude_xy[0], points[:, 1] - self.exclude_xy[1])
            keep &= ~((near < self.exclude_radius) & (points[:, 2] < self.exclude_max_height))
        if not np.any(keep):
            return

        valid_mask = np.zeros((height, width), dtype=np.uint8)
        valid_mask[v[keep], u[keep]] = 1
        world = np.full((height, width, 3), np.nan, dtype=np.float64)
        world[v[keep], u[keep]] = points[keep]
        count, labels, stats, _ = cv2.connectedComponentsWithStats(valid_mask, connectivity=8)

        best = None
        components = []
        for label in range(1, count):
            component = world[labels == label]
            components.append(component)
            if int(stats[label, cv2.CC_STAT_AREA]) < self.minimum_blob_area:
                continue
            radii = np.hypot(component[:, 0] - self.base_xy[0], component[:, 1] - self.base_xy[1])
            score = float(np.percentile(radii, 90.0))
            if best is None or score > best[0]:
                best = (score, component)
        if best is None:
            return

        # The thin fingers often come out as separate small blobs (the opening/closing
        # and the occlusion by the cube split them off): merge every blob whose
        # centroid is close to the chosen one, so the fingertips are not lost.
        center = np.median(best[1], axis=0)
        component = np.concatenate(
            [c for c in components if np.linalg.norm(np.median(c, axis=0) - center) < self.merge_radius]
            or [best[1]]
        )
        if self.max_point_spread > 0.0:
            spread = np.linalg.norm(component - np.median(component, axis=0), axis=1)
            component = component[spread < self.max_point_spread]
        lowest = float(np.percentile(component[:, 2], 5.0))
        tips = component[component[:, 2] <= lowest + self.tip_band]
        if len(tips) < 3:
            return
        # The two fingers are symmetric about the grasp center but come out as blobs
        # of different sizes (perspective, occlusion): use the midpoint of their
        # extent rather than the pixel median, which is pulled toward the larger blob.
        low_xy = np.percentile(tips[:, :2], 2.0, axis=0)
        high_xy = np.percentile(tips[:, :2], 98.0, axis=0)
        center_xy = 0.5 * (low_xy + high_xy)
        position = np.array([center_xy[0], center_xy[1], lowest + self.tip_to_center])
        self.position_history.append(position)
        position = np.median(np.asarray(self.position_history), axis=0)

        message = PointStamped()
        message.header.stamp = rgb_message.header.stamp
        message.header.frame_id = self.world_frame
        message.point.x = float(position[0])
        message.point.y = float(position[1])
        message.point.z = float(position[2])
        self.publisher.publish(message)
        self.last_detection_time = time.monotonic()

    def report_status(self):
        if self.gate.subscriptions is None:
            return  # camera off
        now = time.monotonic()
        if now - self.last_pair_time > 5.0:
            self.get_logger().warning(
                "No synchronized RGB-D frames received; check the camera topics and bridge"
            )
        elif now - self.last_detection_time > 5.0:
            self.get_logger().warning(
                "RGB-D frames are arriving, but no gripper pixels passed the detector filters"
            )


def main(args=None):
    rclpy.init(args=args)
    node = GripperDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
