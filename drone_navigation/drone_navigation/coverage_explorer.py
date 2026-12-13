"""Camera-coverage exploration: send Nav2 to the parts of the depot the downward camera
has not seen yet, until the mission pauses it (white cross found) or nothing is left.

Why not lidar frontiers (explore_lite): the lidar maps the whole hall from a few places,
so frontier exploration would end long before the camera (a 2-4 m footprint) has looked
at every table. Here the "frontier" is the boundary of the area seen by the camera:

  * seen grid (0.2 m cells, map frame): every cycle, the disk of radius seen_radius under
    the drone is marked as seen (only while it flies above min_seen_height)
  * candidates: cells that slam_toolbox's /map knows as free (so inside the walls),
    away from obstacles, not seen yet, not blacklisted
  * candidates are grouped in blocks of block_size; the goal is the candidate nearest
    to the centre of the block with the best  unseen cells / (1 + distance / 5 m)
  * the goal is sent to Nav2's navigate_to_pose; it is replaced when its block has
    been seen (passing over is enough), when Nav2 fails (block blacklisted), or after
    goal_timeout

Same control interface as explore_lite:
  /explore/resume  std_msgs/Bool  true: (re)start, false: stop and cancel the goal
  /explore/status  std_msgs/String  "exploring", "paused", "done"
"""

import heapq
import math

import cv2
import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import Bool, String
from tf2_ros import Buffer, TransformException, TransformListener

from drone_navigation.common import GridSpec, disk_kernel


def choose_goal(candidates, spec, robot_xy, block_size, min_block_cells, blacklist,
                blacklist_radius, distance=None):
    """candidates: bool grid. Returns (goal xy, block key) or (None, None).

    Score = unseen cells / (1 + d)^2: the blocks nearby first, so the drone does not cross
    the depot back and forth. d is the length of the way there (distance: grid from
    path_distance, infinite = unreachable), or the straight line without it."""
    if distance is not None:
        candidates = candidates & np.isfinite(distance)
    rows, cols = np.nonzero(candidates)
    if len(rows) == 0:
        return None, None
    xy = spec.origin + (np.stack([cols, rows], axis=1) + 0.5) * spec.resolution
    keep = np.ones(len(xy), dtype=bool)
    for b in blacklist:
        keep &= np.hypot(xy[:, 0] - b[0], xy[:, 1] - b[1]) > blacklist_radius
    xy = xy[keep]
    if len(xy) == 0:
        return None, None
    keys = np.floor((xy - spec.origin) / block_size).astype(int)
    uniq, inverse, counts = np.unique(keys, axis=0, return_inverse=True, return_counts=True)
    inverse = inverse.ravel()
    best, best_score = None, -1.0
    for k, (key, count) in enumerate(zip(uniq, counts)):
        if count < min_block_cells:
            continue
        members = xy[inverse == k]
        centre = members.mean(axis=0)
        goal = members[np.argmin(np.hypot(members[:, 0] - centre[0], members[:, 1] - centre[1]))]
        if distance is None:
            dist = math.hypot(goal[0] - robot_xy[0], goal[1] - robot_xy[1])
        else:
            c, r = spec.to_cell(goal[None, :])[0]
            dist = distance[r, c]
        score = count / (1.0 + dist) ** 2
        if score > best_score:
            best, best_score = (goal, tuple(key)), score
    return best if best is not None else (None, None)


def path_distance(free, start, resolution):
    """Length in m of the shortest 8-connected way from start (col, row) to every free
    cell (Dijkstra); infinite where there is none."""
    h, w = free.shape
    dist = np.full(free.shape, np.inf)
    c0, r0 = int(start[0]), int(start[1])
    if not (0 <= c0 < w and 0 <= r0 < h):
        return dist
    free = free.copy()
    free[max(r0 - 2, 0):r0 + 3, max(c0 - 2, 0):c0 + 3] = True  # the drone may be near an obstacle
    dist[r0, c0] = 0.0
    heap = [(0.0, r0, c0)]
    moves = [(a, b, resolution * math.hypot(a, b)) for a in (-1, 0, 1) for b in (-1, 0, 1) if a or b]
    while heap:
        cost, r, c = heapq.heappop(heap)
        if cost > dist[r, c]:
            continue
        for a, b, step in moves:
            nr, nc = r + a, c + b
            if 0 <= nr < h and 0 <= nc < w and free[nr, nc] and cost + step < dist[nr, nc] - 1e-9:
                dist[nr, nc] = cost + step
                heapq.heappush(heap, (cost + step, nr, nc))
    return dist


class CoverageExplorer(Node):
    def __init__(self):
        super().__init__("coverage_explorer")
        p = self.declare_parameter
        p("map_topic", "/map")
        p("nav_map_topic", "/nav_map")  # obstacles at the flight height (layer_mapper)
        p("map_frame", "map")
        p("robot_frame", "quadcopter/base_link")
        p("origin_x", -8.0)
        p("origin_y", -8.0)
        p("width", 34.0)
        p("height", 17.0)
        p("resolution", 0.2)
        p("seen_radius", 1.2)  # m on the tables, at the exploration height
        p("min_seen_height", 1.5)  # world z: below this the camera is not exploring
        p("obstacle_clearance", 0.6)  # m from occupied /map cells for a goal
        p("block_size", 2.0)
        p("min_block_cells", 8)
        p("nav_clearance", 0.5)  # m from obstacles at the flight height
        p("goal_timeout", 60.0)
        p("stuck_time", 12.0)  # s without moving 0.3 m: give the goal up
        p("blacklist_radius", 1.0)
        p("start_paused", True)
        self.param = lambda n: self.get_parameter(n).value  # noqa: E731

        self.spec = GridSpec(self.param("origin_x"), self.param("origin_y"),
                             self.param("width"), self.param("height"), self.param("resolution"))
        self.seen = np.zeros(self.spec.shape, dtype=bool)
        self.seen_kernel = disk_kernel(float(self.param("seen_radius")) / self.spec.resolution)
        self.map = None
        self.nav_free = None  # cells clear of obstacles at the flight height
        self.cancelled_at = None  # waiting for Nav2 to finish cancelling a goal
        self.moved_at = self.moved_xy = None
        self.running = not bool(self.param("start_paused"))
        self.goal_handle = None
        self.cancelled_handle = None
        self.goal_key = None
        self.goal_xy = None
        self.goal_sent_at = None
        self.pending = False
        self.blacklist = []
        self.done = False
        self.empty_plans = 0  # plan cycles in a row without a candidate
        self.hops = 0

        self.tf_buffer = Buffer()
        # no spin_thread: a second executor on this node races with the action client
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.nav = ActionClient(self, NavigateToPose, "navigate_to_pose")
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.status_pub = self.create_publisher(String, "/explore/status", latched)
        self.seen_pub = self.create_publisher(OccupancyGrid, "/explore/seen", latched)
        self.create_subscription(OccupancyGrid, self.param("map_topic"), self.on_map, latched)
        self.create_subscription(OccupancyGrid, self.param("nav_map_topic"), self.on_nav_map, latched)
        self.create_subscription(Bool, "/explore/resume", self.on_resume, 10)
        self.create_timer(0.2, self.mark_seen)
        self.create_timer(1.0, self.plan)
        self.create_timer(2.0, self.publish_seen)
        self.set_status("exploring" if self.running else "paused")

    def set_status(self, text):
        self.status_pub.publish(String(data=text))

    def on_map(self, msg):
        self.map = msg

    def on_nav_map(self, msg):
        info = msg.info
        occ = np.array(msg.data, dtype=np.int16).reshape(info.height, info.width) >= 65
        near = cv2.dilate(occ.astype(np.uint8),
                          disk_kernel(float(self.param("nav_clearance")) / info.resolution)) > 0
        rows, cols = np.mgrid[0:self.spec.height, 0:self.spec.width]
        centres = self.spec.origin + (np.stack([cols, rows], axis=-1) + 0.5) * self.spec.resolution
        mc = np.floor((centres[..., 0] - info.origin.position.x) / info.resolution).astype(int)
        mr = np.floor((centres[..., 1] - info.origin.position.y) / info.resolution).astype(int)
        inside = (mc >= 0) & (mc < info.width) & (mr >= 0) & (mr < info.height)
        free = np.ones(self.spec.shape, dtype=bool)
        free[inside] = ~near[mr[inside], mc[inside]]
        self.nav_free = free

    def on_resume(self, msg):
        if msg.data and not self.running:
            self.running = True
            self.done = False
            self.get_logger().info("Exploration resumed")
            self.set_status("exploring")
        elif not msg.data and self.running:
            self.running = False
            self.cancel_goal()
            self.get_logger().info("Exploration paused")
            self.set_status("paused")

    def robot_pose(self):
        try:
            tf = self.tf_buffer.lookup_transform(self.param("map_frame"), self.param("robot_frame"),
                                                 Time(), Duration(seconds=0.05))
        except TransformException:
            return None
        t = tf.transform.translation
        return np.array([t.x, t.y, t.z])

    def mark_seen(self):
        pose = self.robot_pose()
        if pose is None or pose[2] < float(self.param("min_seen_height")):
            return
        cell = self.spec.to_cell(pose[None, :2])[0]
        k = self.seen_kernel
        r = k.shape[0] // 2
        r0, r1 = cell[1] - r, cell[1] + r + 1
        c0, c1 = cell[0] - r, cell[0] + r + 1
        kr0, kc0 = max(0, -r0), max(0, -c0)
        r0, c0 = max(r0, 0), max(c0, 0)
        r1, c1 = min(r1, self.spec.height), min(c1, self.spec.width)
        if r0 >= r1 or c0 >= c1:
            return
        self.seen[r0:r1, c0:c1] |= k[kr0:kr0 + r1 - r0, kc0:kc0 + c1 - c0] > 0

    def candidates(self):
        """Free in /map, clear of obstacles, not yet seen."""
        return self.free_cells() & ~self.seen

    def free_cells(self):
        info = self.map.info
        grid = np.array(self.map.data, dtype=np.int16).reshape(info.height, info.width)
        occ = (grid >= 65).astype(np.uint8)
        clearance = disk_kernel(float(self.param("obstacle_clearance")) / info.resolution)
        near_obstacle = cv2.dilate(occ, clearance) > 0
        free = (grid >= 0) & (grid < 25) & ~near_obstacle
        # sample the slam map at our cell centres
        rows, cols = np.mgrid[0:self.spec.height, 0:self.spec.width]
        centres = self.spec.origin + (np.stack([cols, rows], axis=-1) + 0.5) * self.spec.resolution
        mc = np.floor((centres[..., 0] - info.origin.position.x) / info.resolution).astype(int)
        mr = np.floor((centres[..., 1] - info.origin.position.y) / info.resolution).astype(int)
        inside = (mc >= 0) & (mc < info.width) & (mr >= 0) & (mr < info.height)
        sampled = np.zeros(self.spec.shape, dtype=bool)
        sampled[inside] = free[mr[inside], mc[inside]]
        if self.nav_free is not None:  # also free at the flight height
            sampled &= self.nav_free
        return sampled

    def plan(self):
        if not self.running or self.map is None or self.pending:
            return
        pose = self.robot_pose()
        if pose is None:
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.cancelled_at is not None:
            # A goal sent while Nav2 is still stopping the old one is aborted at once, so
            # wait for the result of the cancelled goal (on_result clears this).
            if now - self.cancelled_at < 5.0:
                return
            self.cancelled_at = None
        if self.goal_handle is not None:
            if self.moved_xy is None or np.hypot(*(pose[:2] - self.moved_xy)) > 0.3:
                self.moved_xy, self.moved_at = pose[:2].copy(), now
            stuck = now - self.moved_at > float(self.param("stuck_time"))
            # keep the goal while its block still has unseen cells and time is left
            cand = self.candidates()
            key = self.goal_key
            bs = float(self.param("block_size"))
            k0 = (self.spec.origin + np.array(key) * bs - self.spec.origin) / self.spec.resolution
            c0, r0 = int(k0[0]), int(k0[1])
            n = int(round(bs / self.spec.resolution))
            remaining = int(cand[max(r0, 0):r0 + n, max(c0, 0):c0 + n].sum())
            timed_out = now - self.goal_sent_at > float(self.param("goal_timeout"))
            if (remaining >= int(self.param("min_block_cells")) or self.hopping) \
                    and not timed_out and not stuck:
                return
            if timed_out or stuck:
                self.get_logger().warning("Exploration goal {}: blacklisted".format(
                    "timed out" if timed_out else "given up, the drone does not move"))
                self.blacklist.append(self.goal_xy)
            self.cancel_goal()
            return
        distance = None
        if self.nav_free is not None:
            distance = path_distance(self.nav_free, self.spec.to_cell(pose[None, :2])[0],
                                     self.spec.resolution)
        goal, key = choose_goal(self.candidates(), self.spec, pose[:2],
                                float(self.param("block_size")), int(self.param("min_block_cells")),
                                self.blacklist, float(self.param("blacklist_radius")),
                                distance)
        if goal is not None:
            self.empty_plans = 0
        else:
            # slam_toolbox only adds a scan after the drone has moved: an empty list may
            # just be a map that has not grown yet. Hop inside the known area first.
            self.empty_plans += 1
            if self.hops < 5:
                hop = self.hop_goal(pose[:2])
                self.get_logger().info(f"No unseen free cell yet (map may be immature): hop {hop}")
                if hop is not None:
                    self.hops += 1
                    self.send_goal(np.array(hop), tuple(np.floor(
                        (np.array(hop) - self.spec.origin) / float(self.param("block_size"))
                    ).astype(int)))
                    self.hopping = True
                    return
            if self.empty_plans < 10:
                return
            if not self.done:
                self.done = True
                self.get_logger().info("Exploration done: the camera has covered every free area")
                self.set_status("done")
            return
        self.send_goal(goal, key)

    def hop_goal(self, xy):
        """Farthest known-free cell within 0.5-2 m of the drone (None if there is none)."""
        rows, cols = np.nonzero(self.free_cells())
        if len(rows) == 0:
            return None
        cells = self.spec.origin + (np.stack([cols, rows], axis=1) + 0.5) * self.spec.resolution
        dist = np.hypot(cells[:, 0] - xy[0], cells[:, 1] - xy[1])
        ok = (dist > 0.5) & (dist < 2.0)
        if not ok.any():
            return None
        return cells[ok][np.argmax(dist[ok])]

    def send_goal(self, goal, key):
        self.hopping = False
        if not self.nav.wait_for_server(timeout_sec=0.5):
            self.get_logger().warning("navigate_to_pose not available yet",
                                      throttle_duration_sec=10.0)
            return
        msg = NavigateToPose.Goal()
        msg.pose = PoseStamped()
        msg.pose.header.frame_id = self.param("map_frame")
        msg.pose.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x = float(goal[0])
        msg.pose.pose.position.y = float(goal[1])
        msg.pose.pose.orientation.w = 1.0
        self.pending = True
        self.goal_key, self.goal_xy = key, goal.copy()
        self.moved_xy = None
        self.goal_sent_at = self.get_clock().now().nanoseconds * 1e-9
        self.get_logger().info(f"Exploration goal ({goal[0]:.1f}, {goal[1]:.1f})")
        self.nav.send_goal_async(msg).add_done_callback(self.on_goal_response)

    def on_goal_response(self, future):
        self.pending = False
        handle = future.result()
        if handle is None or not handle.accepted:
            self.get_logger().warning("Exploration goal rejected: blacklisted")
            self.blacklist.append(self.goal_xy)
            return
        if not self.running:  # paused while the goal was on its way
            handle.cancel_goal_async()
            return
        self.goal_handle = handle
        handle.get_result_async().add_done_callback(
            lambda f, h=handle: self.on_result(f, h))

    def on_result(self, future, handle):
        if handle is self.cancelled_handle:
            self.cancelled_at = self.cancelled_handle = None
            return
        if handle is not self.goal_handle:
            return  # an old, replaced goal
        status = future.result().status
        self.goal_handle = None
        if status not in (GoalStatus.STATUS_SUCCEEDED, GoalStatus.STATUS_CANCELED) and self.running:
            self.get_logger().warning("Nav2 could not reach the exploration goal: blacklisted")
            self.blacklist.append(self.goal_xy)

    def cancel_goal(self):
        if self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()
            self.cancelled_handle = self.goal_handle
            self.cancelled_at = self.get_clock().now().nanoseconds * 1e-9
        self.goal_handle = None

    def publish_seen(self):
        msg = OccupancyGrid()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.param("map_frame")
        msg.info.resolution = self.spec.resolution
        msg.info.width, msg.info.height = self.spec.width, self.spec.height
        msg.info.origin.position.x = float(self.spec.origin[0])
        msg.info.origin.position.y = float(self.spec.origin[1])
        msg.info.origin.orientation.w = 1.0
        msg.data = np.where(self.seen, 0, -1).astype(np.int8).ravel().tolist()
        self.seen_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = CoverageExplorer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
