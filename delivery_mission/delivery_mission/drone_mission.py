"""Quadcopter delivery mission: from the start station (green cross) to the white cross
on the KUKA table, landing for the arm to load it, and back.

Three navigation modes (parameter nav_mode):

  route    no map: fixed waypoints, then the camera finds the white cross and the drone
           lands. Ends when it has landed for the arm.
  explore  first mission in an unknown depot: slam_toolbox builds the map, the
           coverage explorer drives Nav2 over the areas the camera has not seen, until
           the white cross is found. Land, wait for the arm to load the cube, fly back
           to the green cross with Nav2, land, and save the maps and the positions of
           both crosses (map_dir).
  map      later missions on the saved map: AMCL localizes the drone, the white cross
           position comes from the saved mission memory; Nav2 flies there directly,
           then back home as in explore.

States (published lower-case on /<ns>/mission_state, latched):

  WAIT       odometry, camera intrinsics, clock (and Nav2 / maps in the map modes)
  TAKEOFF    arm the velocity controller, climb above the start point
  TRANSIT    (route) fly the waypoints, then to approach_height above the cross
  EXPLORE    (explore) Nav2 + coverage explorer at the exploration layer; stops when
             the white cross has been detected in detection_confirm frames in a row
  CLIMB      climb or descend in place to the flight layer chosen by layer_planner
  NAV        Nav2 flies to the approach point of the target (xy from Nav2's cmd_vel,
             height held by this node)
  DESCEND    down to approach_height at the approach point
  APPROACH   straight to approach_height above the target's nominal position
  SEARCH     down to search_height until the cross is in view
  ALIGN      markerless detection (cross_detector.py): the cross outline is
             intersected with the table plane using the odometry pose; centre on it
             within align_tolerance for align_time
  LAND       descend at landing_speed on the camera estimate
  LANDED     (white cross) disarmed, within land_tolerance of the cross: publishes
             /<ns>/landing_pad and /<ns>/tray_pose for the arm, then (nav modes) waits
             for /delivery/state = "loaded" and for the weight of the cube on the tray
             (payload_scale). After "failed" it waits load_retry_wait more,
             then flies home without the cube
  DEPART     (nav modes) take off again, back out to the approach point, then
             CLIMB / NAV towards the green cross
  HOME       landed on the green cross: maps and mission memory saved
  FAILED

A PI position loop (integral on altitude) turns position targets into the velocity
commands of the MulticopterVelocityControl plugin, and holds the yaw outside NAV.
The odometry is Gazebo's ground truth: world frame = odom frame, and the SLAM map
starts at the same origin, so map ~ world.
"""

import math
import os

import cv2
import numpy as np
import rclpy
import yaml
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Bool, Float64, String

from delivery_mission.cross_detector import R_BASE_OPTICAL, detect_cross

STATUS_SUCCEEDED = 4  # action_msgs/GoalStatus
STATUS_ABORTED = 6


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
    # The camera leads the landing, and nothing moves while the arm loads (param pause_lidar)
    LIDAR_OFF = ("ALIGN", "LAND", "LANDED", "HOME")

    def __init__(self):
        super().__init__("drone_mission")
        p = self.declare_parameter
        p("namespace", "quadcopter")
        p("world_frame", "world")
        p("map_frame", "map")
        p("nav_mode", "route")  # route | explore | map
        # Landing cross: nominal position (the camera gives the precise one). In the map
        # mode it is read from the mission memory instead.
        p("pad_x", 1.3)
        p("pad_y", 0.0)
        p("table_z", 0.0)
        p("cross_size", 0.30)  # m, arm length of both crosses
        p("cross_width", 0.08)  # m, arm width
        p("cross_thickness", 0.002)  # m of paint above table_z
        p("white_max_saturation", 50)  # HSV thresholds of "white" (0-255)
        p("white_min_value", 190)
        p("min_blob_pixels", 40)
        p("detection_confirm", 3)  # frames in a row before the exploration stops
        # Route mode: "x,y,z; x,y,z; ..." (world) flown after the take-off.
        p("waypoints", "")
        # Flight profile (heights above table_z).
        p("cruise_height", 0.9)  # route mode: take-off height above the start point
        p("approach_height", 0.9)  # last leg to a cross
        p("search_height", 0.6)
        p("landing_speed", 0.25)
        p("start_delay", 2.0)  # s of sim time before take-off
        # Layered navigation (explore / map modes): world z of the flight layers, same
        # as layer_mapper; the exploration flies in explore_layer.
        p("layer_heights", "0.9 1.4 1.9 2.4 2.9")  # string: "z0 z1 ..." (spaces or commas)
        p("band_half", 0.5)
        p("explore_layer", -1)  # -1: the highest
        p("robot_radius", 0.45)
        p("nav_stuck_time", 10.0)  # s without moving 0.3 m during NAV: act on it
        p("change_height", True)  # climb / descend during a leg (layer_planner.plan_route)
        p("climb_weight", 1.0)  # 1.0: the shortest 3D path, climbs count like any metre
        p("approach_min", 0.9)  # m, approach point ring around a cross
        p("approach_max", 1.8)
        p("nav_retries", 2)
        p("load_wait", 3.0)  # s after "loaded" before leaving
        p("payload_mass", 0.05)  # kg, the cube: on board if the scale shows more than half
        p("load_retry_wait", 10.0)  # s after "failed" for a late "loaded", then home empty
        p("nav_settle", 1.5)  # s of hovering after a height change, the costmaps refill
        # Sensors only while they are needed (sensor_throttle then slows them down)
        p("pause_lidar", False)  # off from ALIGN to the next take-off, and at HOME
        p("camera_on_demand", False)  # on only while looking for a cross
        p("map_dir", os.path.expanduser("~/ros2_ws/src/drone_maps"))
        # Position loop.
        p("kp_xy", 0.9)
        p("ki_xy", 0.5)
        p("kp_z", 1.2)
        p("ki_z", 0.3)
        p("z_integral_zone", 100.0)  # m, integrate only this close to the target
        p("kp_yaw", 1.0)
        p("max_speed_xy", 0.6)  # approach, search and alignment
        p("transit_speed", 1.5)  # m/s along the route waypoints
        p("max_speed_z", 0.5)
        p("near_speed", 0.0)  # m/s next to an obstacle while Nav2 flies; 0: no limit
        p("near_distance", 0.8)  # m from the obstacle, where near_speed has to be reached
        p("brake", 1.0)  # m/s^2
        p("waypoint_tolerance", 0.10)
        p("align_tolerance", 0.02)
        p("align_time", 1.5)
        p("detection_timeout", 1.0)  # s without the cross before the target is frozen
        p("land_tolerance", 0.05)
        # Camera mounting (camera_link in base_link, see quadcopter_macro.xacro).
        p("camera_offset", [0.075, 0.0, -0.025])
        p("tray_offset_z", 0.0113)  # base_link -> payload_link
        p("rest_height", 0.052)  # base_link above the surface when landed

        self.mode = str(self.param("nav_mode"))
        if self.mode not in ("route", "explore", "map"):
            raise ValueError(f"nav_mode must be route, explore or map, not {self.mode}")
        self.ns = "/" + self.param("namespace").strip("/")
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.cmd_pub = self.create_publisher(Twist, f"{self.ns}/cmd_vel", 10)
        self.enable_pub = self.create_publisher(Bool, f"{self.ns}/enable", 10)
        self.state_pub = self.create_publisher(String, f"{self.ns}/mission_state", latched)
        self.pad_pub = self.create_publisher(PoseStamped, f"{self.ns}/landing_pad", latched)
        self.tray_pub = self.create_publisher(PoseStamped, f"{self.ns}/tray_pose", latched)
        self.debug_pub = self.create_publisher(Image, f"{self.ns}/camera/cross_debug", 1)
        self.create_subscription(Odometry, f"{self.ns}/odom", self.on_odom, 10)
        self.info_sub = self.create_subscription(
            CameraInfo, f"{self.ns}/camera/camera_info", self.on_info, qos_profile_sensor_data)
        self.lidar_pub = self.create_publisher(Bool, f"{self.ns}/lidar/enable", latched)
        self.lidar_on = True
        self.camera_pub = self.create_publisher(Bool, f"{self.ns}/camera/enable", latched)
        self.image_sub = None  # see set_sensors

        self.bridge = CvBridge()
        self.K = None
        self.route = self.parse_waypoints(self.param("waypoints"))
        self.route_index = 0
        self.odom = None
        self.detect_color = "white"
        self.pad_world = None  # latest cross position from the camera (world)
        self.pad_stamp = None
        self.pad_samples = []
        self.confirm_count = 0
        self.bias_body = np.zeros(2)  # m/s, learnt velocity offset in the heading frame
        self.hold_xy = None
        self.rejected = []  # false cross detections (world xy)
        self.state = None
        self.state_start = None
        self.target = None
        self.yaw_ref = None
        self.z_integral = 0.0
        self.aligned_since = None
        self.touchdown_since = None
        self.land_target = None
        # layered navigation (explore / map)
        self.heights = [float(z) for z in str(self.param("layer_heights")).replace(",", " ").split()]
        self.explore_layer = int(self.param("explore_layer")) % len(self.heights)
        self.comparison = None  # running comparison of the heights (state PLAN)
        self.clearance = None  # (layer grid, distance of each cell from its obstacles)
        self.plan_costmap = None  # lethal cells of the height planner's costmap
        self.on_ground = False
        self.layers = [None] * len(self.heights)  # occupied bool grids from layer_mapper
        self.layers_free = [None] * len(self.heights)  # cells the lidar saw free
        self.layer_spec = None
        self.nav_cmd = None
        self.nav_cmd_stamp = None
        self.nav_result = None
        self.nav_attempts = 0
        self.nav_goal_id = 0  # results of older goals are ignored
        self.nav_handle = None
        self.nav_moved_xy = self.nav_moved_at = None
        self.leg_layer = None
        self.pieces = []  # flat pieces of the leg: (layer, xy of the end)
        self.piece = 0
        self.approach_xy = None
        self.target_xy = np.array([self.param("pad_x"), self.param("pad_y")], dtype=float)
        self.target_kind = "white"
        self.home_xy = None
        self.white_xy = None  # white cross measured by the camera in this mission
        self.delivery_state = None
        self.mass = None  # kg on the tray (payload_scale), None: no scale
        self.mass_since = None  # (cube on board?, since when)
        self.masses = []  # since the take-off with the cube
        self.loaded_at = self.load_failed_at = None
        self.settle = float(self.param("nav_settle"))
        self.explore_status = None

        if self.mode != "route":
            # Imported here so that the route mode runs without Nav2 installed.
            from nav2_msgs.action import ComputePathToPose, NavigateToPose
            from nav2_msgs.srv import ClearEntireCostmap
            from rclpy.action import ActionClient
            from std_srvs.srv import Trigger
            from drone_navigation.common import GridSpec, path_length
            from drone_navigation.layer_planner import (
                approach_point, column_free, connected, fill_layers, plan_route)
            self.NavigateToPose = NavigateToPose
            self.ComputePathToPose = ComputePathToPose
            self.path_length = path_length
            self.ClearEntireCostmap = ClearEntireCostmap
            self.Trigger = Trigger
            self.GridSpec = GridSpec
            self.approach_point = approach_point
            self.column_free = column_free
            self.connected = connected
            self.fill_layers = fill_layers
            self.plan_route = plan_route
            self.route_pub = self.create_publisher(Path, f"{self.ns}/route", latched)
            self.nav = ActionClient(self, NavigateToPose, "navigate_to_pose")
            self.planner = ActionClient(self, ComputePathToPose,
                                        "/height_planner/compute_path_to_pose")
            self.plan_map_pub = self.create_publisher(OccupancyGrid, f"{self.ns}/plan_map", latched)
            self.create_subscription(OccupancyGrid, "/height_planner/global_costmap/costmap",
                                     self.on_plan_costmap, latched)
            self.layer_pub = self.create_publisher(Float64, f"{self.ns}/active_layer", latched)
            self.resume_pub = self.create_publisher(Bool, "/explore/resume", 10)
            self.create_subscription(Twist, "/cmd_vel", self.on_nav_cmd, 10)
            self.create_subscription(String, "/explore/status", self.on_explore_status, latched)
            self.create_subscription(String, "/delivery/state", self.on_delivery, latched)
            self.create_subscription(Float64, f"{self.ns}/payload/mass", self.on_mass, 10)
            for i in range(len(self.heights)):
                self.create_subscription(OccupancyGrid, f"/drone_map/layer_{i}",
                                         lambda m, i=i: self.on_layer(i, m), latched)
            self.clear_clients = [
                self.create_client(ClearEntireCostmap, "/global_costmap/clear_entirely_global_costmap"),
                self.create_client(ClearEntireCostmap, "/local_costmap/clear_entirely_local_costmap"),
            ]
            self.save_client = self.create_client(Trigger, "/layer_mapper/save")
            if self.mode == "map":
                self.load_memory()

        self.set_state("WAIT")
        self.timer = self.create_timer(0.05, self.step)

    # ----------------------------------------------------------------- helpers
    def param(self, name):
        return self.get_parameter(name).value

    def parse_waypoints(self, text):
        route = []
        for chunk in str(text).replace("\n", ";").split(";"):
            if not chunk.strip():
                continue
            values = [float(v) for v in chunk.replace(" ", ",").split(",") if v.strip()]
            if len(values) != 3:
                raise ValueError(f"waypoint '{chunk}' must be x,y,z")
            route.append(np.array(values))
        if route:
            self.get_logger().info("Route: " + " -> ".join(
                "({:.1f}, {:.1f}, {:.1f})".format(*w) for w in route))
        return route

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def set_state(self, state, publish=True):
        self.state = state
        self.state_start = self.now()
        self.z_integral = 0.0
        self.get_logger().info(f"Mission state: {state}")
        self.set_sensors(state)
        if publish:
            self.state_pub.publish(String(data=state.lower()))

    def set_sensors(self, state):
        """The lidar is paused in the states LIDAR_OFF, and back before the take-off. The camera
        looks only for crosses."""
        if self.param("pause_lidar"):
            on = state not in self.LIDAR_OFF
            if on != self.lidar_on:
                self.lidar_on = on
                self.get_logger().info("Lidar " + ("on" if on else "paused"))
                self.lidar_pub.publish(Bool(data=on))
        camera = not self.param("camera_on_demand") or state in (
            "WAIT", "EXPLORE", "DESCEND", "APPROACH", "SEARCH", "ALIGN", "LAND")
        if camera != (self.image_sub is not None):
            self.camera_pub.publish(Bool(data=camera))
        if camera and self.image_sub is None:
            self.image_sub = self.create_subscription(
                Image, f"{self.ns}/camera/image", self.on_image, qos_profile_sensor_data)
        elif not camera and self.image_sub is not None:
            self.destroy_subscription(self.image_sub)
            self.image_sub = None

    def position(self):
        p = self.odom.pose.pose.position
        return np.array([p.x, p.y, p.z])

    def table_z(self):
        return float(self.param("table_z"))

    def approach_z(self):
        return self.table_z() + float(self.param("approach_height"))

    def memory_path(self):
        return os.path.join(os.path.expanduser(self.param("map_dir")), "mission_memory.yaml")

    def load_memory(self):
        path = self.memory_path()
        try:
            with open(path) as f:
                memory = yaml.safe_load(f) or {}
        except OSError:
            self.get_logger().error(f"No mission memory in {path}: run nav_mode:=explore first")
            return
        if "white_cross" in memory:
            self.target_xy = np.array(memory["white_cross"][:2], dtype=float)
            self.get_logger().info("White cross from the mission memory: ({:.2f}, {:.2f})".format(
                *self.target_xy))

    def save_memory(self):
        folder = os.path.expanduser(self.param("map_dir"))
        os.makedirs(folder, exist_ok=True)
        memory = {"frame": self.param("map_frame"), "layer_heights": self.heights}
        if self.white_xy is not None:
            memory["white_cross"] = [float(v) for v in self.white_xy]
        if self.home_xy is not None:
            memory["green_cross"] = [float(v) for v in self.home_xy]
        with open(self.memory_path(), "w") as f:
            yaml.safe_dump(memory, f, default_flow_style=None)
        self.get_logger().info(f"Mission memory written to {self.memory_path()}")

    # --------------------------------------------------------------- callbacks
    def on_odom(self, msg):
        self.odom = msg

    def on_info(self, msg):
        if self.K is None and msg.k[0] > 0.0:
            self.K = np.array(msg.k, dtype=float).reshape(3, 3)
            self.get_logger().info(f"Camera intrinsics: fx={self.K[0, 0]:.1f} cx={self.K[0, 2]:.1f}")
            if self.info_sub is not None:  # it would keep the camera on
                self.destroy_subscription(self.info_sub)
                self.info_sub = None

    def on_nav_cmd(self, msg):
        self.nav_cmd = msg
        self.nav_cmd_stamp = self.now()

    def on_explore_status(self, msg):
        self.explore_status = msg.data

    def on_delivery(self, msg):
        self.delivery_state = msg.data

    def on_mass(self, msg):
        self.mass = msg.data
        on_board = self.mass > 0.5 * float(self.param("payload_mass"))
        if self.mass_since is None or self.mass_since[0] != on_board:
            self.mass_since = (on_board, self.now())
        if self.loaded_at is not None and self.state not in ("LANDED", "HOME"):
            self.masses.append(self.mass)
            if self.cube_on_board() is False:
                self.get_logger().error(
                    f"The scale shows {1000 * self.mass:.0f} g: the cube is gone",
                    throttle_duration_sec=10.0)

    def cube_on_board(self):
        """What the scale says once it has said it for 1 s; None: no scale, or not sure yet."""
        if self.mass_since is None or self.now() - self.mass_since[1] < 1.0:
            return None
        return self.mass_since[0]

    def on_layer(self, index, msg):
        info = msg.info
        spec = self.GridSpec(info.origin.position.x, info.origin.position.y,
                             info.width * info.resolution, info.height * info.resolution,
                             info.resolution)
        spec.width, spec.height = info.width, info.height
        self.layer_spec = spec
        self.layers[index] = np.array(msg.data, dtype=np.int8).reshape(info.height, info.width)
        self.layers_free[index] = self.layers[index] == 0
        self.layers[index] = self.layers[index] >= 50

    def on_image(self, msg):
        if self.K is None or self.odom is None:
            return
        image = self.bridge.imgmsg_to_cv2(msg, desired_encoding="rgb8")
        rot = quat_to_matrix(self.odom.pose.pose.orientation)
        cam_center = self.position() + rot @ np.array(self.param("camera_offset"), dtype=float)
        plane_z = self.table_z() + float(self.param("cross_thickness"))
        best, candidates = detect_cross(
            image, self.K, cam_center, rot @ R_BASE_OPTICAL, plane_z,
            arm_length=float(self.param("cross_size")),
            arm_width=float(self.param("cross_width")),
            max_saturation=int(self.param("white_max_saturation")),
            min_value=int(self.param("white_min_value")),
            min_area_px=int(self.param("min_blob_pixels")),
            color=self.detect_color)
        if best is not None and self.state == "EXPLORE" and any(
                np.linalg.norm(best["position"][:2] - q) < 1.0 for q in self.rejected):
            best = None
        if best is not None and self.state == "EXPLORE":
            # the hits must agree on one spot, or they are different things
            if self.confirm_count and np.linalg.norm(
                    best["position"][:2] - self.pad_world[:2]) > 0.15:
                self.confirm_count = 0
            self.get_logger().info("{} cross candidate at ({:.2f}, {:.2f}) iou {:.2f}".format(
                self.detect_color, *best["position"][:2], best["iou"]))
        if best is not None:
            self.pad_world = best["position"]
            self.pad_stamp = self.now()
            self.confirm_count += 1
            if self.state == "ALIGN":
                self.pad_samples.append(self.pad_world.copy())
                self.pad_samples = self.pad_samples[-20:]
        else:
            self.confirm_count = 0
        if self.debug_pub.get_subscription_count() > 0:
            debug = cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
            for c in candidates:  # blobs of the right colour that failed the shape test: red
                if c is not best:
                    cv2.drawContours(debug, [c["contour"]], -1, (0, 0, 255), 1)
            if best is not None:
                cv2.drawContours(debug, [best["contour"]], -1, (0, 255, 0), 2)
                cv2.putText(debug, "{} cross ({:.2f}, {:.2f})".format(
                    self.detect_color, *best["position"][:2]),
                    (5, 15), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 0), 1)
            out = self.bridge.cv2_to_imgmsg(debug, encoding="bgr8")
            out.header = msg.header
            self.debug_pub.publish(out)

    # ------------------------------------------------------------------ control
    def fly_to(self, target, vz_override=None, max_xy=None):
        """PI position loop -> velocity command (world frame turned into the heading frame)."""
        pos = self.position()
        err = target - pos
        v_xy = float(self.param("kp_xy")) * err[:2]
        speed = np.linalg.norm(v_xy)
        if max_xy is None:
            max_xy = float(self.param("max_speed_xy"))
        if speed > max_xy:
            v_xy *= max_xy / speed
        vz = self.altitude_command(err[2]) if vz_override is None else vz_override
        yaw = yaw_of(self.odom.pose.pose.orientation)
        yaw_err = math.atan2(math.sin(self.yaw_ref - yaw), math.cos(self.yaw_ref - yaw))
        c, s = math.cos(yaw), math.sin(yaw)
        cmd = Twist()
        self.learn_bias(err[:2], yaw)
        cmd.linear.x = float(c * v_xy[0] + s * v_xy[1] + self.bias_body[0])
        cmd.linear.y = float(-s * v_xy[0] + c * v_xy[1] + self.bias_body[1])
        cmd.linear.z = vz
        cmd.angular.z = float(self.param("kp_yaw")) * yaw_err
        self.cmd_pub.publish(cmd)
        return err

    def learn_bias(self, err_xy, yaw):
        """Integral action near the target: the velocity controller has a constant offset
        along the body axes (off-centre mass), so it is learnt in the heading frame."""
        if np.linalg.norm(err_xy) > 0.25:
            return
        c, s = math.cos(yaw), math.sin(yaw)
        body = np.array([c * err_xy[0] + s * err_xy[1], -s * err_xy[0] + c * err_xy[1]])
        self.bias_body = np.clip(self.bias_body + float(self.param("ki_xy")) * body * 0.05,
                                 -0.2, 0.2)

    def altitude_command(self, z_err):
        dt = 0.05
        if abs(z_err) < float(self.param("z_integral_zone")):  # not during a climb: overshoot
            self.z_integral = float(np.clip(self.z_integral + z_err * dt, -1.0, 1.0))
        vz = float(self.param("kp_z")) * z_err + float(self.param("ki_z")) * self.z_integral
        max_z = float(self.param("max_speed_z"))
        return float(np.clip(vz, -max_z, max_z))

    def fly_nav(self, layer_z):
        """Horizontal velocity from Nav2 (/cmd_vel, already in the heading frame); this node
        holds the height at layer_z and the heading."""
        cmd = Twist()
        if self.nav_cmd_stamp is not None and self.now() - self.nav_cmd_stamp < 0.5:
            scale = self.near_obstacle_scale(math.hypot(self.nav_cmd.linear.x, self.nav_cmd.linear.y))
            cmd.linear.x = self.nav_cmd.linear.x * scale
            cmd.linear.y = self.nav_cmd.linear.y * scale
        if abs(cmd.linear.x) + abs(cmd.linear.y) > 1e-3:
            self.hold_xy = None
        else:
            # Nav2 is idle: zero velocity lets the drone slide, so hold the position
            pos = self.position()
            if self.hold_xy is None:
                self.hold_xy = pos[:2].copy()
            v = np.clip(float(self.param("kp_xy")) * (self.hold_xy - pos[:2]), -0.3, 0.3)
            yaw = yaw_of(self.odom.pose.pose.orientation)
            self.learn_bias(self.hold_xy - pos[:2], yaw)
            cmd.linear.x = float(math.cos(yaw) * v[0] + math.sin(yaw) * v[1] + self.bias_body[0])
            cmd.linear.y = float(-math.sin(yaw) * v[0] + math.cos(yaw) * v[1] + self.bias_body[1])
        cmd.linear.z = self.altitude_command(layer_z - self.position()[2])
        yaw_err = self.yaw_ref - yaw_of(self.odom.pose.pose.orientation)
        cmd.angular.z = float(self.param("kp_yaw")) * math.atan2(math.sin(yaw_err), math.cos(yaw_err))
        self.cmd_pub.publish(cmd)

    def near_obstacle_scale(self, speed):
        """Nav2 flies fast; near an obstacle of this height the speed is limited to near_speed,
        and before it to what still allows braking to near_speed in time."""
        near = float(self.param("near_speed"))
        if near <= 0.0 or not self.maps_ready():
            return 1.0
        # Where the height changes the drone stops: arrive there at 0.4 m/s, 0.3 m before it
        stop = 1.0
        if self.piece + 1 < len(self.pieces) and self.pieces[self.piece + 1][0] != self.leg_layer:
            left = np.linalg.norm(self.pieces[self.piece][1] - self.position()[:2]) - 0.3
            stop = min(1.0, math.sqrt(0.4 ** 2 + 2.0 * float(self.param("brake")) * max(0.0, left))
                       / max(speed, 1e-3))
        if speed <= near:
            return stop
        grid, spec = self.layers[self.leg_layer], self.layer_spec
        if self.clearance is None or self.clearance[0] is not grid:
            free = (~np.asarray(grid, dtype=bool)).astype(np.uint8)
            self.clearance = (grid, cv2.distanceTransform(free, cv2.DIST_L2, 5) * spec.resolution)
        c, r = spec.to_cell(self.position()[None, :2])[0]
        if not (0 <= c < spec.width and 0 <= r < spec.height):
            return min(stop, near / speed)
        room = max(0.0, self.clearance[1][r, c] - float(self.param("near_distance")))
        return min(stop, math.sqrt(near ** 2 + 2.0 * float(self.param("brake")) * room) / speed)

    def hold_yaw_here(self):
        self.yaw_ref = yaw_of(self.odom.pose.pose.orientation)

    # ---------------------------------------------------------- navigation API
    def set_active_layer(self, index):
        self.layer_pub.publish(Float64(data=self.heights[index]))

    def clear_costmaps(self):
        for client in self.clear_clients:
            if client.service_is_ready():
                client.call_async(self.ClearEntireCostmap.Request())

    def maps_ready(self):
        return self.layer_spec is not None and all(layer is not None for layer in self.layers)

    def plan_leg(self):
        """Approach point next to the target, then compare the heights (see compare_step):
        self.comparison is set while that runs."""
        self.comparison = None
        pos = self.position()
        if not self.maps_ready():
            self.get_logger().warning("No layer maps yet: flying the exploration layer")
            self.approach_xy = self.target_xy.copy()
            self.leg_layer = self.explore_layer
            self.pieces, self.piece = [(self.leg_layer, self.approach_xy)], 0
            return
        # Free at every height (the drone descends there), with some margin so that Nav2 can
        # really reach it; if there is no such point, settle for less.
        everywhere, radius = np.any(self.layers, axis=0), float(self.param("robot_radius"))
        for occupied, clearance in ((everywhere, radius + 0.2), (everywhere, radius),
                                    (self.layers[0], radius)):
            point = self.approach_point(occupied, self.layer_spec, self.target_xy, pos[:2],
                                        clearance,
                                        float(self.param("approach_min")),
                                        float(self.param("approach_max")))
            if point is not None:
                break
        if point is None:
            self.get_logger().warning("No free approach point around the target: using its xy")
            point = self.target_xy.copy()
        self.approach_xy = np.asarray(point, dtype=float)
        filled = self.fill_layers(self.layers, self.layers_free)
        self.comparison = {"filled": filled, "start": pos, "results": [], "index": -1,
                           "phase": "next", "since": self.now(), "begin": self.now()}

    # ------------------------------------------------- comparison of the heights
    def on_plan_costmap(self, msg):
        if self.layer_spec is not None and (msg.info.width, msg.info.height) != (
                self.layer_spec.width, self.layer_spec.height):
            return  # the default costmap: it has no map yet
        data = np.array(msg.data, dtype=np.int8).reshape(msg.info.height, msg.info.width)
        self.plan_costmap = data == 100  # lethal cells (99 = inscribed radius)

    def height_result(self, reason, path=None):
        """Store the result of the current height and go on with the next."""
        c = self.comparison
        z = self.heights[c["index"]]
        total = None
        if path is not None:
            climb = abs(z - c["start"][2]) + abs(z - self.approach_z())
            length = self.path_length(path)
            total = length + float(self.param("climb_weight")) * climb
            reason = f"Nav2 path {length:.2f} m + vertical {climb:.2f} m = {total:.2f} m"
        c["results"].append((c["index"], total, path, reason))
        c["phase"], c["since"] = "next", self.now()

    def compare_step(self):
        """One step of the comparison: for each height, show its map to the height planner,
        wait until its costmap really has it, and ask Nav2 for the path. True when done."""
        c, t = self.comparison, self.now()
        waited = t - c["since"]
        if c["phase"] == "next":
            c["index"] += 1
            if c["index"] >= len(self.heights):
                return True
            i = c["index"]
            args = (c["filled"], self.heights, float(self.param("band_half")), self.layer_spec)
            radius = float(self.param("robot_radius"))
            if not self.column_free(*args, c["start"][:2], c["start"][2], self.heights[i], radius):
                self.height_result("blocked above/below the start")
            elif not self.column_free(*args, self.approach_xy, self.approach_z(),
                                      self.heights[i], radius):
                self.height_result("blocked above/below the goal")
            elif not self.connected(c["filled"][i], self.layer_spec, c["start"][:2],
                                    self.approach_xy, radius):
                self.height_result("no way through")  # surely none: no need to ask Nav2
            else:
                self.plan_costmap = None
                self.publish_plan_map(c["filled"][i])
                c["phase"], c["since"] = "map", t
                return False
            return self.compare_step()  # already answered: the next height at once
        elif c["phase"] == "map":
            if self.plan_costmap is not None and self.planner.server_is_ready() \
                    and np.array_equal(self.plan_costmap, c["filled"][c["index"]]):
                goal = self.ComputePathToPose.Goal()
                goal.start = self.plan_pose(c["start"][:2])
                goal.goal = self.plan_pose(self.approach_xy)
                goal.use_start = True
                goal.planner_id = "GridBased"
                c["phase"], c["since"] = "path", t
                self.planner.send_goal_async(goal).add_done_callback(
                    lambda f, c=c, i=c["index"]: self.on_plan_goal(f, c, i))
            elif waited > 10.0:
                self.height_result("the height planner did not take the map")
        elif c["phase"] == "path" and waited > 10.0:
            self.height_result("no answer from the height planner")
        return False

    def plan_pose(self, xy):
        pose = PoseStamped()
        pose.header.frame_id = self.param("map_frame")
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x, pose.pose.position.y = float(xy[0]), float(xy[1])
        pose.pose.orientation.w = 1.0
        return pose

    def publish_plan_map(self, occupied):
        msg = OccupancyGrid()
        msg.header.frame_id = self.param("map_frame")
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.info.resolution = self.layer_spec.resolution
        msg.info.width, msg.info.height = self.layer_spec.width, self.layer_spec.height
        msg.info.origin.position.x = float(self.layer_spec.origin[0])
        msg.info.origin.position.y = float(self.layer_spec.origin[1])
        msg.info.origin.orientation.w = 1.0
        msg.data = np.where(occupied, 100, 0).astype(np.int8).ravel().tolist()
        self.plan_map_pub.publish(msg)

    def on_plan_goal(self, future, comparison, index):
        handle = future.result()
        if handle is not None and handle.accepted:
            handle.get_result_async().add_done_callback(
                lambda f: self.on_plan_result(f, comparison, index))
        elif comparison is self.comparison and comparison["index"] == index:
            self.height_result("refused by the height planner")

    def on_plan_result(self, future, comparison, index):
        if comparison is not self.comparison or comparison["index"] != index \
                or comparison["phase"] != "path":
            return  # too late
        points = [(p.pose.position.x, p.pose.position.y) for p in future.result().result.path.poses]
        if future.result().status != STATUS_SUCCEEDED or len(points) < 2 \
                or np.linalg.norm(np.array(points[-1]) - self.approach_xy) > 0.5:
            self.height_result("no Nav2 path")
        else:
            self.height_result("", [comparison["start"][:2], *points, self.approach_xy])

    def finish_plan(self):
        """Take the height with the shortest 3D path. Only if Nav2 has no path at any single
        height: a route that changes the height on the way (plan_route), same rule."""
        c, self.comparison = self.comparison, None
        found = [r for r in c["results"] if r[1] is not None]
        best = min(found, key=lambda r: r[1])[0] if found else None
        self.get_logger().info("Heights compared for the leg to the {} cross ({:.1f} s), approach "
                               "point ({:.2f}, {:.2f}):".format(
                                   self.target_kind, self.now() - c["begin"], *self.approach_xy))
        for i, _, _, reason in c["results"]:
            self.get_logger().info("  z = {:.1f} m: {}{}".format(
                self.heights[i], reason, "  <- shortest" if i == best else ""))
        if best is not None:
            self.leg_layer = best
            self.pieces, self.piece = [(best, self.approach_xy)], 0
            self.publish_route([(best, next(r[2] for r in found if r[0] == best))])
            return
        route = None
        if self.param("change_height"):
            overhead = [np.any(self.layers[i + 1:], axis=0) if i + 1 < len(self.layers)
                        else np.zeros_like(self.layers[i]) for i in range(len(self.layers))]
            route = self.plan_route(c["filled"], self.heights, float(self.param("band_half")),
                                    self.layer_spec, c["start"][:2], c["start"][2],
                                    self.approach_xy, self.approach_z(),
                                    float(self.param("robot_radius")),
                                    float(self.param("climb_weight")), change_penalty=0.0,
                                    clearance_weight=0.1, overhead=overhead)
        if route is not None:
            self.pieces = [(layer, points[-1]) for layer, points in route["segments"]]
            self.piece = 0
            self.leg_layer = self.pieces[0][0]
            self.publish_route(route["segments"])
            self.get_logger().info(
                "No single height works: {:.1f} m with {} height changes: ".format(
                    route["length"], route["climbs"])
                + " -> ".join("z {:.1f} to ({:.1f}, {:.1f})".format(self.heights[i], *xy)
                              for i, xy in self.pieces))
            return
        self.leg_layer = int(np.argmax(self.heights))
        self.pieces, self.piece = [(self.leg_layer, self.approach_xy)], 0
        self.get_logger().warning("No height has a known path: trying z = {:.1f} m".format(
            self.heights[self.leg_layer]))

    def publish_route(self, segments):
        """The whole leg in 3D, for RViz."""
        msg = Path()
        msg.header.frame_id = self.param("map_frame")
        msg.header.stamp = self.get_clock().now().to_msg()
        for layer, points in segments:
            for xy in points:
                pose = PoseStamped()
                pose.header = msg.header
                pose.pose.position.x, pose.pose.position.y = float(xy[0]), float(xy[1])
                pose.pose.position.z = self.heights[layer]
                pose.pose.orientation.w = 1.0
                msg.poses.append(pose)
        self.route_pub.publish(msg)

    def next_piece(self):
        """The flat piece is flown: change the height if the next one needs it."""
        end = self.pieces[self.piece][1]
        self.piece += 1
        layer = self.pieces[self.piece][0]
        self.nav_attempts = 0
        self.target = np.array([*end, self.heights[layer]])
        if layer != self.leg_layer:
            self.get_logger().info("Changing height: z {:.1f} -> {:.1f} at ({:.1f}, {:.1f})".format(
                self.heights[self.leg_layer], self.heights[layer], *end))
            self.leg_layer = layer
            self.set_active_layer(layer)
            self.set_state("CLIMB")
        else:
            self.settle = 0.0  # same height, same costmap: fly on
            self.set_state("NAV_START", publish=False)

    def send_nav_goal(self, xy):
        if not self.nav.wait_for_server(timeout_sec=0.1):
            return False
        goal = self.NavigateToPose.Goal()
        goal.pose.header.frame_id = self.param("map_frame")
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(xy[0])
        goal.pose.pose.position.y = float(xy[1])
        goal.pose.pose.orientation.w = 1.0
        self.nav_result = None
        self.nav_moved_xy = None
        self.nav_goal_id += 1
        self.nav.send_goal_async(goal).add_done_callback(
            lambda f, i=self.nav_goal_id: self.on_nav_goal(f, i))
        return True

    def on_nav_goal(self, future, goal_id):
        handle = future.result()
        if goal_id != self.nav_goal_id:
            if handle is not None and handle.accepted:
                handle.cancel_goal_async()
            return
        if handle is None or not handle.accepted:
            self.nav_result = STATUS_ABORTED
            return
        self.nav_handle = handle
        handle.get_result_async().add_done_callback(lambda f: self.on_nav_result(f, goal_id))

    def on_nav_result(self, future, goal_id):
        if goal_id == self.nav_goal_id:
            self.nav_result = future.result().status

    def cancel_nav(self):
        self.nav_goal_id += 1  # its result no longer matters
        if self.nav_handle is not None:
            self.nav_handle.cancel_goal_async()
            self.nav_handle = None

    def nav_stuck(self):
        """The drone has not moved 0.3 m for nav_stuck_time."""
        xy, now = self.position()[:2], self.now()
        if self.nav_moved_xy is None or np.linalg.norm(xy - self.nav_moved_xy) > 0.3:
            self.nav_moved_xy, self.nav_moved_at = xy.copy(), now
        return now - self.nav_moved_at > float(self.param("nav_stuck_time"))

    def close_enough(self):
        """On the last piece of the leg, next to the approach point and the target, with the
        way down free: the descent can start from here."""
        pos = self.position()
        return (self.piece + 1 == len(self.pieces) and self.maps_ready()
                and np.linalg.norm(pos[:2] - self.approach_xy) < 1.0
                and np.linalg.norm(pos[:2] - self.target_xy) < float(self.param("approach_max"))
                and self.column_free(self.layers, self.heights, float(self.param("band_half")),
                                     self.layer_spec, pos[:2], pos[2], self.approach_z(),
                                     float(self.param("robot_radius"))))

    def start_leg(self, kind, xy, retry=False):
        """Plan a leg to a cross; PLAN then climbs to the chosen height."""
        self.target_kind = kind
        self.target_xy = np.asarray(xy, dtype=float)
        self.detect_color = kind
        if not retry:
            self.nav_attempts = 0
        self.plan_leg()
        self.target = self.position().copy()  # hover here while the heights are compared
        self.set_state("PLAN")

    # --------------------------------------------------------------- the FSM
    def step(self):
        if self.odom is None:
            return
        t = self.now()
        elapsed = t - self.state_start
        table_z = self.table_z()
        tol = float(self.param("waypoint_tolerance"))

        if self.state == "WAIT":
            ready = self.K is not None and t > 0.0 and elapsed > float(self.param("start_delay"))
            if ready and self.mode != "route" and not self.nav.server_is_ready():
                ready = False
                self.get_logger().info("Waiting for Nav2 (navigate_to_pose)",
                                       throttle_duration_sec=10.0)
            if ready and self.mode == "map" and not self.maps_ready():
                ready = False
                self.get_logger().info("Waiting for the saved layer maps",
                                       throttle_duration_sec=10.0)
            if ready:
                start = self.position()
                self.home_xy = start[:2].copy()
                self.hold_yaw_here()
                if self.mode == "route":
                    z = table_z + float(self.param("cruise_height"))
                elif self.mode == "explore":
                    z = self.heights[self.explore_layer]
                    self.set_active_layer(self.explore_layer)
                else:
                    self.on_ground = True
                    self.start_leg("white", self.target_xy)
                    return
                self.target = np.array([start[0], start[1], z])
                self.set_state("TAKEOFF")
            return

        if self.state == "PLAN":
            if not self.on_ground:
                self.fly_to(self.target)
            if self.comparison is not None:
                if not self.compare_step():
                    return
                self.finish_plan()
            self.target = np.array([*self.target[:2], self.heights[self.leg_layer]])
            self.set_active_layer(self.leg_layer)
            self.set_state("TAKEOFF" if self.on_ground else "CLIMB")
            self.on_ground = False
            return

        if self.state == "TAKEOFF":
            if elapsed < 1.0:  # repeat the arm command until the bridge has delivered it
                self.enable_pub.publish(Bool(data=True))
            err = self.fly_to(self.target)
            if abs(err[2]) < tol:
                if self.mode == "route":
                    self.route_index = 0
                    self.target = self.next_route_target()
                    self.set_state("TRANSIT")
                elif self.mode == "explore":
                    self.detect_color = "white"
                    self.confirm_count = 0
                    self.set_state("EXPLORE")
                else:
                    self.clear_costmaps()
                    self.settle = float(self.param("nav_settle"))
                    self.set_state("NAV_START", publish=False)

        elif self.state == "TRANSIT":
            on_route = self.route_index < len(self.route)
            max_xy = float(self.param("transit_speed")) if on_route else None
            err = self.fly_to(self.target, max_xy=max_xy)
            if np.linalg.norm(err) < tol:
                if on_route:
                    self.get_logger().info("Waypoint {} reached ({:.1f}, {:.1f}, {:.1f})".format(
                        self.route_index + 1, *self.target))
                    self.route_index += 1
                    self.target = self.next_route_target()
                else:
                    self.enter_search()

        elif self.state == "EXPLORE":
            if self.explore_status != "exploring" and int(round(elapsed * 20)) % 20 == 0:
                self.resume_pub.publish(Bool(data=True))  # once a second until it runs
            self.fly_nav(self.heights[self.explore_layer])
            if self.confirm_count >= int(self.param("detection_confirm")):
                self.resume_pub.publish(Bool(data=False))
                self.white_xy = self.pad_world[:2].copy()
                self.get_logger().info("White cross found by the camera at ({:.2f}, {:.2f}): "
                                       "exploration stopped".format(*self.white_xy))
                self.hold_yaw_here()
                self.start_leg("white", self.white_xy)
            elif self.explore_status == "done":
                self.get_logger().error("Exploration finished without seeing the white cross")
                self.set_state("FAILED")

        elif self.state == "CLIMB":
            err = self.fly_to(self.target)
            if abs(err[2]) < tol:
                self.clear_costmaps()
                self.settle = float(self.param("nav_settle"))
                self.set_state("NAV_START", publish=False)

        elif self.state == "NAV_START":
            # hover while the costmaps refill, then hand over to Nav2
            self.fly_to(np.array([*self.position()[:2], self.heights[self.leg_layer]])
                        if self.target is None else self.target)
            if elapsed >= self.settle and self.send_nav_goal(self.pieces[self.piece][1]):
                self.nav_attempts += 1
                self.set_state("NAV")

        elif self.state == "NAV":
            self.fly_nav(self.heights[self.leg_layer])
            if self.nav_result is None:
                if not self.nav_stuck():
                    return
                self.cancel_nav()
                if self.close_enough():
                    self.get_logger().info("Nav2 stopped close to the approach point: "
                                           "descending from here")
                    self.approach_xy = self.position()[:2].copy()
                    self.nav_result = STATUS_SUCCEEDED
                else:
                    self.get_logger().warning("The drone does not move")
                    self.nav_result = STATUS_ABORTED
            self.hold_yaw_here()
            if self.nav_result == STATUS_SUCCEEDED and self.piece + 1 < len(self.pieces):
                self.next_piece()
            elif self.nav_result == STATUS_SUCCEEDED:
                self.target = np.array([*self.approach_xy, self.approach_z()])
                self.set_state("DESCEND")
            elif self.nav_attempts <= int(self.param("nav_retries")):
                self.get_logger().warning("Nav2 did not reach the approach point: re-planning")
                self.start_leg(self.target_kind, self.target_xy, retry=True)
            else:
                self.get_logger().error("Nav2 failed to reach the approach point")
                self.set_state("FAILED")

        elif self.state == "DESCEND":
            err = self.fly_to(self.target)
            if np.linalg.norm(err) < tol:
                self.target = np.array([*self.target_xy, self.approach_z()])
                self.set_state("APPROACH")

        elif self.state == "APPROACH":
            err = self.fly_to(self.target)
            if np.linalg.norm(err) < tol:
                self.enter_search()

        elif self.state == "SEARCH":
            err = self.fly_to(self.target)
            fresh = self.pad_stamp is not None and t - self.pad_stamp < 0.5
            if fresh and abs(err[2]) < tol:
                self.pad_samples = []
                self.aligned_since = None
                self.set_state("ALIGN")
            elif elapsed > 20.0 and not fresh and self.mode == "explore" \
                    and self.target_kind == "white":
                self.rejected.append(np.array(self.target_xy[:2], dtype=float))
                self.get_logger().warning(
                    "No cross at ({:.2f}, {:.2f}): false detection, exploring again".format(
                        *self.rejected[-1]))
                layer = self.explore_layer
                self.set_active_layer(layer)
                self.target = np.array([*self.position()[:2], self.heights[layer]])
                self.set_state("TAKEOFF")
            elif elapsed > 20.0 and not fresh:
                self.get_logger().warning(f"{self.target_kind.capitalize()} cross not in view yet",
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
                        "Centred over the {} cross at ({:.3f}, {:.3f}, {:.3f}) (camera estimate)".format(
                            self.target_kind, *self.land_target))
                    if self.target_kind == "white":
                        self.publish_pose(self.pad_pub, self.land_target, 0.0)
                    self.touchdown_since = None
                    self.set_state("LAND")
            else:
                self.aligned_since = None
            if not fresh and t - self.pad_stamp > 10.0:
                self.get_logger().warning("Cross lost while aligning: searching again")
                self.enter_search()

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

        elif self.state == "LANDED":
            self.cmd_pub.publish(Twist())
            if self.mode == "route":
                return
            # The arm says when it is out of the way, the scale whether the cube is there
            if self.delivery_state == "loaded" and self.loaded_at is None:
                if self.mass is None:
                    self.loaded_at = t
                    self.get_logger().info("The arm reports the cube loaded (no scale)")
                elif self.cube_on_board():
                    self.loaded_at = t
                    self.load_failed_at = None
                    self.get_logger().info(
                        f"The arm is done and the scale shows {1000 * self.mass:.0f} g: loaded")
                elif self.cube_on_board() is False and self.load_failed_at is None:
                    self.load_failed_at = t
                    self.get_logger().warning(
                        "The arm reports the cube loaded, but the scale shows {:.0f} g: waiting {:.0f} "
                        "s, then home without it".format(1000 * self.mass,
                                                         float(self.param("load_retry_wait"))))
            elif self.delivery_state == "failed" and self.load_failed_at is None:
                self.load_failed_at = t
                self.get_logger().warning("The arm could not load the cube: waiting {:.0f} s, then "
                                          "home without it".format(float(self.param("load_retry_wait"))))
            if (self.loaded_at is not None and t - self.loaded_at > float(self.param("load_wait"))) \
                    or (self.loaded_at is None and self.load_failed_at is not None
                        and t - self.load_failed_at > float(self.param("load_retry_wait"))):
                self.hold_yaw_here()
                self.target = np.array([*self.position()[:2], self.approach_z()])
                self.set_state("DEPART")

        elif self.state == "DEPART":
            if elapsed < 1.0:
                self.enable_pub.publish(Bool(data=True))
            err = self.fly_to(self.target)
            if abs(err[2]) < tol:
                # back out under the arm the way the drone came in, then home
                self.target = np.array([*self.approach_xy, self.approach_z()])
                self.set_state("DEPART_OUT", publish=False)

        elif self.state == "DEPART_OUT":
            err = self.fly_to(self.target)
            if np.linalg.norm(err) < tol:
                self.hold_yaw_here()
                self.start_leg("green", self.home_xy)

        elif self.state in ("HOME", "FAILED"):
            self.cmd_pub.publish(Twist())

    def enter_search(self):
        self.target = np.array([self.target_xy[0], self.target_xy[1],
                                self.table_z() + self.param("search_height")])
        self.set_state("SEARCH")

    def finish_landing(self):
        self.cmd_pub.publish(Twist())
        for _ in range(3):
            self.enable_pub.publish(Bool(data=False))
        pos = self.position()
        miss = float(np.linalg.norm(pos[:2] - self.land_target[:2]))
        if miss > float(self.param("land_tolerance")):
            self.get_logger().error(
                f"Touched down {miss * 1000:.0f} mm from the {self.target_kind} cross")
            self.set_state("FAILED")
            return
        if self.target_kind == "green":
            self.get_logger().info(
                f"HOME: landed on the green cross ({miss * 1000:.0f} mm from its centre)"
                + (" WITHOUT the cube"
                   if self.loaded_at is None or self.cube_on_board() is False else ""))
            if self.masses:
                self.get_logger().info(
                    "Scale: {:.1f} g now, {:.1f} to {:.1f} g in flight (mean {:.1f})".format(
                        1000 * self.mass, 1000 * min(self.masses), 1000 * max(self.masses),
                        1000 * sum(self.masses) / len(self.masses)))
            self.set_state("HOME")
            self.save_maps()
            return
        self.white_xy = self.land_target[:2].copy()  # the precise, aligned estimate
        if self.approach_xy is None:  # route mode
            self.approach_xy = pos[:2].copy()
        rot = quat_to_matrix(self.odom.pose.pose.orientation)
        tray = pos + rot @ np.array([0.0, 0.0, float(self.param("tray_offset_z"))])
        self.publish_pose(self.tray_pub, tray, yaw_of(self.odom.pose.pose.orientation))
        self.get_logger().info(
            f"LANDED on the white cross ({miss * 1000:.0f} mm from its centre). Tray at "
            f"({tray[0]:.3f}, {tray[1]:.3f}, {tray[2]:.3f}): ready for the payload")
        self.set_state("LANDED")
        if self.mode != "route":
            self.save_memory()

    def save_maps(self):
        if self.mode == "route":
            return
        self.save_memory()
        if self.mode != "explore":
            return
        if self.save_client.service_is_ready():
            self.save_client.call_async(self.Trigger.Request()).add_done_callback(
                lambda f: self.get_logger().info(f"Maps: {f.result().message}"))
        else:
            self.get_logger().warning("layer_mapper/save not available: maps not saved")

    def next_route_target(self):
        """Next route waypoint, or the approach point above the landing cross."""
        if self.route_index < len(self.route):
            return self.route[self.route_index].copy()
        return np.array([self.target_xy[0], self.target_xy[1], self.approach_z()])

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
