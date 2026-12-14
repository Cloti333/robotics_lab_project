"""Markerless red-cube localization from the fixed RGB-D camera.

1. HSV threshold of the red hue band (red wraps around hue 0) + morphology.
2. Largest red blob = cube. With max_blob_extent (something else is red too, like the drone's
   arms): the blob whose top face is closest to the cube's.
3. With depth: back-project the blob pixels to world points, keep the top face
   (points within a few millimeters of the highest point), take its median as the top
   face center and subtract half the cube size along z. This needs no table model.
4. Without a valid depth image: intersect the ray through the blob centroid with the
   horizontal plane at the expected cube-center height (fallback).

Publishes geometry_msgs/PointStamped (world frame) on /cube/position and an annotated
image on /cube/debug_image when someone subscribes to it.
"""

from collections import deque
import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import PointStamped
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import Image

from kuka_vision.camera_gate import IMAGE_QOS, CameraGate
from kuka_vision.camera_model import (
    camera_from_parameters,
    declare_camera_parameters,
    depth_to_meters,
)


def face_error(extents, cube_size):
    """How far a top face (5th to 95th percentile, x and y) is from the one of the cube [m]."""
    return float(np.max(np.abs(np.asarray(extents) - 0.9 * cube_size)))


class CubeDetector(Node):
    def __init__(self):
        super().__init__("cube_detector")

        self.declare_parameter(
            "image_topic",
            "/overhead_camera/image",
        )
        self.declare_parameter(
            "depth_topic",
            "/overhead_camera/depth_image",
        )
        self.declare_parameter("position_topic", "/cube/position")
        self.declare_parameter("world_frame", "world")
        declare_camera_parameters(self)
        self.declare_parameter("cube_size", 0.04)
        self.declare_parameter("cube_center_z", 0.02)  # plane used by the RGB-only fallback
        self.declare_parameter("minimum_blob_area", 30.0)
        self.declare_parameter("top_face_band", 0.006)  # m below the highest point
        self.declare_parameter("max_depth_age", 0.2)  # s between RGB and depth stamps
        self.declare_parameter("use_depth", True)
        # Reject red blobs whose top face is larger than this (m, x or y extent), e.g.
        # the red arms of the quadcopter; 0 disables the check (needs depth).
        self.declare_parameter("max_blob_extent", 0.0)
        # Workspace box (world frame, m): red blobs whose 3D position falls outside are
        # ignored, e.g. the red bricks and barrels of the depot (needs depth).
        self.declare_parameter("workspace_min", [-1.0, -1.5, -0.05])
        self.declare_parameter("workspace_max", [2.5, 1.5, 1.5])

        self.position_topic = self.get_parameter("position_topic").value
        self.world_frame = self.get_parameter("world_frame").value
        self.camera = camera_from_parameters(self)
        self.cube_size = float(self.get_parameter("cube_size").value)
        self.workspace_min = np.array(self.get_parameter("workspace_min").value, dtype=float)
        self.workspace_max = np.array(self.get_parameter("workspace_max").value, dtype=float)
        self.cube_center_z = float(self.get_parameter("cube_center_z").value)
        self.minimum_blob_area = float(self.get_parameter("minimum_blob_area").value)
        self.top_face_band = float(self.get_parameter("top_face_band").value)
        self.max_depth_age = float(self.get_parameter("max_depth_age").value)
        self.use_depth = bool(self.get_parameter("use_depth").value)
        self.max_blob_extent = float(self.get_parameter("max_blob_extent").value)

        self.bridge = CvBridge()
        # RGB and depth frames arrive separately and some are lost when the simulation is
        # slow: keep the last ones of both and pair them by stamp.
        self.depth_frames = deque(maxlen=10)  # (stamp, depth in metres)
        self.rgb_frames = deque(maxlen=10)  # messages still without a depth frame
        self.latest_depth = None
        self.latest_depth_stamp = None
        self.last_method = None
        self.publisher = self.create_publisher(PointStamped, self.position_topic, 10)
        self.debug_publisher = self.create_publisher(Image, "/cube/debug_image", 1)
        self.gate = CameraGate(self, self.subscribe, self.on_camera)
        self.get_logger().info(f"Publishing cube positions on {self.position_topic}")

    def subscribe(self):
        topics = [("image_topic", self.image_callback)]
        if self.use_depth:
            topics.append(("depth_topic", self.depth_callback))
        return [self.create_subscription(Image, self.get_parameter(name).value, callback, IMAGE_QOS)
                for name, callback in topics]

    def on_camera(self, _enabled):  # nothing left from before the pause
        self.depth_frames.clear()
        self.rgb_frames.clear()

    def depth_callback(self, message):
        try:
            depth = self.bridge.imgmsg_to_cv2(message, desired_encoding="passthrough")
        except Exception as exc:  # cv_bridge raises several exception types
            self.get_logger().error(f"Could not decode depth image: {exc}")
            return
        self.latest_depth = depth_to_meters(depth)
        self.latest_depth_stamp = Time.from_msg(message.header.stamp)
        self.depth_frames.append((self.latest_depth_stamp, self.latest_depth))
        self.process_pairs()

    def image_callback(self, message):
        if self.latest_depth is None:  # no depth camera (so far): table-plane method
            self.process_image(message)
            return
        self.rgb_frames.append(message)
        self.process_pairs()

    def process_pairs(self):
        """Process the newest RGB frame that has a depth frame of the same time."""
        for i in range(len(self.rgb_frames) - 1, -1, -1):
            message = self.rgb_frames[i]
            if self._matching_depth(message, None) is None:
                continue
            for _ in range(i + 1):  # this one and the older ones are done
                self.rgb_frames.popleft()
            self.process_image(message)
            return

    def process_image(self, message):
        try:
            image = self.bridge.imgmsg_to_cv2(message, desired_encoding="rgb8")
        except Exception as exc:
            self.get_logger().error(f"Could not decode camera image: {exc}")
            return
        height, width = image.shape[:2]

        hsv = cv2.cvtColor(image, cv2.COLOR_RGB2HSV)
        red_low = cv2.inRange(hsv, np.array([0, 100, 60]), np.array([12, 255, 255]))
        red_high = cv2.inRange(hsv, np.array([168, 100, 60]), np.array([180, 255, 255]))
        mask = cv2.bitwise_or(red_low, red_high)
        kernel = np.ones((3, 3), dtype=np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)

        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if not contours:
            return
        contours = sorted(contours, key=cv2.contourArea, reverse=True)
        depth = self._matching_depth(message, (height, width))
        position = None
        method = "plane"
        contour = None
        best = None  # with max_blob_extent: how far the chosen top face is from the cube's
        for candidate in contours:
            if cv2.contourArea(candidate) < self.minimum_blob_area:
                break
            if depth is None:
                contour = candidate
                break
            blob = np.zeros(mask.shape, dtype=np.uint8)
            cv2.drawContours(blob, [candidate], -1, 255, thickness=cv2.FILLED)
            blob &= mask
            result = self._position_from_depth(blob, depth, width, height)
            if result is None:
                if self.max_blob_extent <= 0.0:
                    contour = candidate
                    break
                continue
            center, extents = result
            if np.any(center < self.workspace_min) or np.any(center > self.workspace_max):
                continue  # outside the arm's workspace (depot background)
            if self.max_blob_extent > 0.0:
                if np.max(extents) > self.max_blob_extent:
                    continue  # too large for the cube (e.g. a red drone arm)
                # A propeller can hide part of a drone arm, and the rest is small enough but
                # still larger in the image than the cube: take the best top face, not the first
                error = face_error(extents, self.cube_size)
                if best is not None and error >= best:
                    continue
                best = error
            contour, position, method = candidate, center, "depth"
            if best is None:
                break
        if contour is None:
            return

        if position is None:
            moments = cv2.moments(contour)
            if moments["m00"] <= 0.0:
                return
            u = moments["m10"] / moments["m00"]
            v = moments["m01"] / moments["m00"]
            position = self.camera.pixel_on_plane(u, v, width, height, self.cube_center_z)
            if position is None:
                return
            if np.any(position < self.workspace_min) or np.any(position > self.workspace_max):
                return  # outside the arm's workspace

        if method != self.last_method:
            self.get_logger().info(f"Cube localization method: {method}")
            self.last_method = method

        point = PointStamped()
        point.header.stamp = message.header.stamp
        point.header.frame_id = self.world_frame
        point.point.x = float(position[0])
        point.point.y = float(position[1])
        point.point.z = float(position[2])
        self.publisher.publish(point)

        if self.debug_publisher.get_subscription_count() > 0:
            self._publish_debug(image, contour, position, message.header, method)

    def _matching_depth(self, rgb_message, shape):
        if not self.depth_frames:
            return None
        stamp = Time.from_msg(rgb_message.header.stamp)
        age, depth = min(((abs((stamp - t).nanoseconds), d) for t, d in self.depth_frames),
                         key=lambda item: item[0])
        if age * 1e-9 > self.max_depth_age:
            return None
        if shape is not None and depth.shape != shape:
            depth = cv2.resize(depth, (shape[1], shape[0]), interpolation=cv2.INTER_NEAREST)
        return depth

    def _position_from_depth(self, blob, depth, width, height):
        v, u = np.nonzero(blob)
        d = depth[v, u]
        valid = np.isfinite(d) & (d > 0.05) & (d < 9.5)
        if np.count_nonzero(valid) < 10:
            return None
        points = self.camera.pixels_to_world(u[valid], v[valid], d[valid], width, height)
        top_z = np.percentile(points[:, 2], 95.0)
        top = points[points[:, 2] >= top_z - self.top_face_band]
        if len(top) < 5:
            return None
        center = np.median(top, axis=0)
        center[2] = top_z - 0.5 * self.cube_size
        extents = np.percentile(top[:, :2], 95.0, axis=0) - np.percentile(top[:, :2], 5.0, axis=0)
        return center, extents

    def _publish_debug(self, image, contour, position, header, method):
        debug = cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
        cv2.drawContours(debug, [contour], -1, (0, 255, 0), 2)
        pixel = self.camera.world_to_pixel(position, image.shape[1], image.shape[0])
        if pixel is not None:
            cv2.drawMarker(debug, (int(pixel[0]), int(pixel[1])), (255, 0, 0),
                           cv2.MARKER_CROSS, 20, 2)
        label = f"cube ({position[0]:.3f}, {position[1]:.3f}, {position[2]:.3f}) [{method}]"
        cv2.putText(debug, label, (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 255, 0), 2)
        msg = self.bridge.cv2_to_imgmsg(debug, encoding="bgr8")
        msg.header = header
        self.debug_publisher.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = CubeDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
