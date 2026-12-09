"""Fly the quadcopter from its start pose onto the ArUco landing pad and report arrival.

The drone only knows a rough waypoint for the pad (pad_x, pad_y). The precise landing
point comes from its downward camera:

  WAIT      odometry, camera intrinsics and a running clock
  TAKEOFF   arm the velocity controller, climb to cruise_height above the start point
  TRANSIT   fly at cruise_height to the rough pad waypoint
  SEARCH    descend to search_height above the table and look for the marker
  ALIGN     detect the ArUco marker, estimate its world position from the camera
            (pose estimation + odometry attitude) and centre base_link over it;
            done when the horizontal error stays below align_tolerance for align_time
  LAND      descend at landing_speed above the measured pad position
  LANDED    touchdown detected: stop and disarm the motors, then publish
              /quadcopter/mission_state  = "landed"               (latched)
              /quadcopter/landing_pad    = marker pose seen by the camera (latched)
              /quadcopter/tray_pose      = payload tray pose, world frame (latched)
            Arrival is reported only if the marker was seen and the drone touched
            down within land_tolerance of it, so the arm can trust the tray pose.

A PI position loop (integral on altitude) turns position targets into the velocity
commands of the MulticopterVelocityControl plugin, and holds the yaw at its start value.
"""

import math

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Bool, String


def quat_to_matrix(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class DroneMission(Node):
    def __init__(self):
        super().__init__("drone_mission")
        p = self.declare_parameter
        p("namespace", "quadcopter")
        p("world_frame", "world")
        # Landing pad: rough waypoint (the camera gives the precise position).
        p("pad_x", 1.3)
        p("pad_y", 0.0)
        p("table_z", 0.0)
        p("marker_id", 0)
        p("marker_size", 0.20)  # m, black square side
        # Flight profile (heights above table_z).
        p("cruise_height", 0.9)
        p("search_height", 0.6)
        p("landing_speed", 0.25)
        p("start_delay", 2.0)  # s of sim time before take-off
        # Position loop.
        p("kp_xy", 0.9)
        p("kp_z", 1.2)
        p("ki_z", 0.3)
        p("kp_yaw", 1.0)
        p("max_speed_xy", 0.6)
        p("max_speed_z", 0.5)
        p("waypoint_tolerance", 0.10)
        p("align_tolerance", 0.02)
        p("align_time", 1.5)
        p("detection_timeout", 1.0)  # s without the marker before the target is frozen
        p("land_tolerance", 0.05)
        # Camera mounting (camera_link in base_link, see quadcopter_macro.xacro).
        p("camera_offset", [0.075, 0.0, -0.025])
        p("tray_offset_z", 0.0113)  # base_link -> payload_link
        p("rest_height", 0.052)  # base_link above the surface when landed

        self.ns = "/" + self.param("namespace").strip("/")
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.cmd_pub = self.create_publisher(Twist, f"{self.ns}/cmd_vel", 10)
        self.enable_pub = self.create_publisher(Bool, f"{self.ns}/enable", 10)
        self.state_pub = self.create_publisher(String, f"{self.ns}/mission_state", latched)
        self.pad_pub = self.create_publisher(PoseStamped, f"{self.ns}/landing_pad", latched)
        self.tray_pub = self.create_publisher(PoseStamped, f"{self.ns}/tray_pose", latched)
        self.debug_pub = self.create_publisher(Image, f"{self.ns}/camera/aruco_debug", 1)
        self.create_subscription(Odometry, f"{self.ns}/odom", self.on_odom, 10)
        self.create_subscription(CameraInfo, f"{self.ns}/camera/camera_info", self.on_info,
                                 qos_profile_sensor_data)
        self.create_subscription(Image, f"{self.ns}/camera/image", self.on_image,
                                 qos_profile_sensor_data)

        self.bridge = CvBridge()
        self.dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        self.detector_params = cv2.aruco.DetectorParameters_create()
        self.K = None
        self.D = None
        self.odom = None
        self.pad_world = None  # latest marker position from the camera (world)
        self.pad_stamp = None
        self.pad_samples = []
        self.state = None
        self.state_start = None
        self.target = None
        self.yaw_ref = None
        self.z_integral = 0.0
        self.aligned_since = None
        self.touchdown_since = None
        self.land_target = None
        self.set_state("WAIT")
        self.timer = self.create_timer(0.05, self.step)

    # ----------------------------------------------------------------- helpers
    def param(self, name):
        return self.get_parameter(name).value

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def set_state(self, state):
        self.state = state
        self.state_start = self.now()
        self.z_integral = 0.0
        self.get_logger().info(f"Mission state: {state}")
        self.state_pub.publish(String(data=state.lower()))

    def position(self):
        p = self.odom.pose.pose.position
        return np.array([p.x, p.y, p.z])

    # --------------------------------------------------------------- callbacks
    def on_odom(self, msg):
        self.odom = msg

    def on_info(self, msg):
        if self.K is None and msg.k[0] > 0.0:
            self.K = np.array(msg.k, dtype=float).reshape(3, 3)
            self.D = np.array(msg.d, dtype=float) if len(msg.d) else np.zeros(5)
            self.get_logger().info(f"Camera intrinsics: fx={self.K[0, 0]:.1f} cx={self.K[0, 2]:.1f}")

    def detect_markers(self, gray):
        """ArUco detection that survives the small, aliased marker of the 320x240 camera.

        The simulated camera renders the marker texture without anti-aliasing, and at
        ~80 px some views fail the bit check. A light blur, then a 2x upscale, are tried
        before giving up; corners are returned in the original image coordinates.
        """
        attempts = [(gray, 1.0),
                    (cv2.GaussianBlur(gray, (3, 3), 0), 1.0),
                    (cv2.resize(gray, None, fx=2.0, fy=2.0, interpolation=cv2.INTER_LINEAR), 2.0)]
        for image, scale in attempts:
            corners, ids, _ = cv2.aruco.detectMarkers(image, self.dictionary,
                                                      parameters=self.detector_params)
            if ids is not None and int(self.param("marker_id")) in ids.flatten().tolist():
                return [c / scale for c in corners], ids
        return (), None

    def on_image(self, msg):
        if self.K is None or self.odom is None:
            return
        image = self.bridge.imgmsg_to_cv2(msg, desired_encoding="rgb8")
        gray = cv2.cvtColor(image, cv2.COLOR_RGB2GRAY)
        corners, ids = self.detect_markers(gray)
        found = None
        if ids is not None:
            for c, i in zip(corners, ids.flatten()):
                if int(i) == int(self.param("marker_id")):
                    found = c
        if found is not None:
            _, tvecs, _ = cv2.aruco.estimatePoseSingleMarkers(
                [found], float(self.param("marker_size")), self.K, self.D)
            t = tvecs[0][0]  # marker centre in the optical frame (x right, y down, z forward)
            off = np.array(self.param("camera_offset"), dtype=float)
            # Camera looks down: optical z -> -base z, optical x -> -base y, optical y -> -base x.
            in_base = off + np.array([-t[1], -t[0], -t[2]])
            rot = quat_to_matrix(self.odom.pose.pose.orientation)
            self.pad_world = self.position() + rot @ in_base
            self.pad_stamp = self.now()
            if self.state == "ALIGN":
                self.pad_samples.append(self.pad_world.copy())
                self.pad_samples = self.pad_samples[-20:]
        if self.debug_pub.get_subscription_count() > 0:
            debug = cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
            if ids is not None:
                cv2.aruco.drawDetectedMarkers(debug, corners, ids)
            out = self.bridge.cv2_to_imgmsg(debug, encoding="bgr8")
            out.header = msg.header
            self.debug_pub.publish(out)

    # ------------------------------------------------------------------ control
    def fly_to(self, target, vz_override=None):
        """PI position loop -> velocity command (world frame turned into the heading frame)."""
        pos = self.position()
        err = target - pos
        v_xy = float(self.param("kp_xy")) * err[:2]
        speed = np.linalg.norm(v_xy)
        max_xy = float(self.param("max_speed_xy"))
        if speed > max_xy:
            v_xy *= max_xy / speed
        if vz_override is None:
            dt = 0.05
            self.z_integral = float(np.clip(self.z_integral + err[2] * dt, -1.0, 1.0))
            vz = float(self.param("kp_z")) * err[2] + float(self.param("ki_z")) * self.z_integral
            max_z = float(self.param("max_speed_z"))
            vz = float(np.clip(vz, -max_z, max_z))
        else:
            vz = vz_override
        yaw = yaw_of(self.odom.pose.pose.orientation)
        yaw_err = math.atan2(math.sin(self.yaw_ref - yaw), math.cos(self.yaw_ref - yaw))
        c, s = math.cos(yaw), math.sin(yaw)
        cmd = Twist()
        cmd.linear.x = float(c * v_xy[0] + s * v_xy[1])
        cmd.linear.y = float(-s * v_xy[0] + c * v_xy[1])
        cmd.linear.z = vz
        cmd.angular.z = float(self.param("kp_yaw")) * yaw_err
        self.cmd_pub.publish(cmd)
        return err

    def step(self):
        if self.odom is None:
            return
        t = self.now()
        elapsed = t - self.state_start
        table_z = float(self.param("table_z"))
        pad_xy = np.array([self.param("pad_x"), self.param("pad_y")], dtype=float)

        if self.state == "WAIT":
            if self.K is not None and t > 0.0 and elapsed > float(self.param("start_delay")):
                start = self.position()
                self.yaw_ref = yaw_of(self.odom.pose.pose.orientation)
                self.target = np.array([start[0], start[1], table_z + self.param("cruise_height")])
                self.set_state("TAKEOFF")
            return

        if self.state == "TAKEOFF":
            if elapsed < 1.0:  # repeat the arm command until the bridge has delivered it
                self.enable_pub.publish(Bool(data=True))
            err = self.fly_to(self.target)
            if abs(err[2]) < float(self.param("waypoint_tolerance")):
                self.target = np.array([pad_xy[0], pad_xy[1], self.target[2]])
                self.set_state("TRANSIT")

        elif self.state == "TRANSIT":
            err = self.fly_to(self.target)
            if np.linalg.norm(err) < float(self.param("waypoint_tolerance")):
                self.target = np.array([pad_xy[0], pad_xy[1], table_z + self.param("search_height")])
                self.set_state("SEARCH")

        elif self.state == "SEARCH":
            err = self.fly_to(self.target)
            fresh = self.pad_stamp is not None and t - self.pad_stamp < 0.5
            if fresh and abs(err[2]) < float(self.param("waypoint_tolerance")):
                self.pad_samples = []
                self.set_state("ALIGN")
            elif elapsed > 20.0 and not fresh:
                self.get_logger().warning("Marker not in view: searching around the waypoint",
                                          throttle_duration_sec=5.0)

        elif self.state == "ALIGN":
            fresh = self.pad_stamp is not None and t - self.pad_stamp < float(self.param("detection_timeout"))
            if fresh:
                self.target = np.array([self.pad_world[0], self.pad_world[1],
                                        table_z + self.param("search_height")])
            err = self.fly_to(self.target)
            centred = fresh and np.linalg.norm(err[:2]) < float(self.param("align_tolerance"))
            if centred:
                if self.aligned_since is None:
                    self.aligned_since = t
                elif t - self.aligned_since > float(self.param("align_time")) and len(self.pad_samples) >= 5:
                    self.land_target = np.median(np.array(self.pad_samples), axis=0)
                    self.get_logger().info(
                        "Centred over the marker at ({:.3f}, {:.3f}, {:.3f}) (camera estimate)".format(
                            *self.land_target))
                    self.publish_pose(self.pad_pub, self.land_target, 0.0)
                    self.set_state("LAND")
            else:
                self.aligned_since = None

        elif self.state == "LAND":
            target = np.array([self.land_target[0], self.land_target[1], self.position()[2]])
            self.fly_to(target, vz_override=-float(self.param("landing_speed")))
            pos = self.position()
            vz = self.odom.twist.twist.linear.z
            near_ground = pos[2] < self.land_target[2] + float(self.param("rest_height")) + 0.03
            if near_ground and abs(vz) < 0.05:
                if self.touchdown_since is None:
                    self.touchdown_since = t
                elif t - self.touchdown_since > 0.5:
                    self.finish_landing()
            else:
                self.touchdown_since = None

        elif self.state in ("LANDED", "FAILED"):
            self.cmd_pub.publish(Twist())

    def finish_landing(self):
        self.cmd_pub.publish(Twist())
        for _ in range(3):
            self.enable_pub.publish(Bool(data=False))
        pos = self.position()
        miss = float(np.linalg.norm(pos[:2] - self.land_target[:2]))
        if miss > float(self.param("land_tolerance")):
            self.get_logger().error(f"Touched down {miss * 1000:.0f} mm from the marker")
            self.set_state("FAILED")
            return
        rot = quat_to_matrix(self.odom.pose.pose.orientation)
        tray = pos + rot @ np.array([0.0, 0.0, float(self.param("tray_offset_z"))])
        self.publish_pose(self.tray_pub, tray, yaw_of(self.odom.pose.pose.orientation))
        self.get_logger().info(
            f"LANDED on the marker ({miss * 1000:.0f} mm from its centre). Tray at "
            f"({tray[0]:.3f}, {tray[1]:.3f}, {tray[2]:.3f}): ready for the payload")
        self.set_state("LANDED")

    def publish_pose(self, publisher, position, yaw):
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.param("world_frame")
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = (float(v) for v in position)
        msg.pose.orientation.z = math.sin(0.5 * yaw)
        msg.pose.orientation.w = math.cos(0.5 * yaw)
        publisher.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = DroneMission()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
