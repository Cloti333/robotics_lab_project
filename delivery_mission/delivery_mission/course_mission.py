"""Obstacle course: the delivery, through walls whose openings are at different heights.

Same delivery as drone_mission (white cross, landing, cube, home), same self-localization as
window_mission (height from the lidar, x / y from slam_toolbox or AMCL). The drone knows
roughly where the arm is, not what stands in between. It repeats, until the arm is in reach:

  SWEEP   up and down on the spot: maps every flight height of the part it can see
  PLAN    the shortest way to the arm, at one height (Nav2) or changing height on the way
          (layer_planner.plan_route), as if the part never seen were free
  fly     only as far as the map goes: at the first clear place in unseen space, sweep again

The flight home uses the map made on the way. With nav_mode:=map there are no sweeps.
Frames: map = the start pose, z = height above the floor (tabletops at table_z).
"""

import math

import cv2
import numpy as np
import rclpy
from std_msgs.msg import Bool

from delivery_mission.drone_mission import DroneMission
from delivery_mission.window_mission import WindowMission


def cut_path(points, known, clearance, spec, sweeps, room=(1.7, 1.3, 0.9), min_move=1.5):
    """points: [(layer, xy)] every 0.1 m or so. Index where to stop and look around: the
    first place with enough room at every height, once the path has entered space the lidar
    has not seen (known: one grid per layer). None: the whole path is known.
    room: distances from the mapped obstacles, the best first. Only the front of a wall is
    mapped before crossing it, so behind it the largest one leaves room for its thickness."""
    unseen, after = False, []
    for i, (layer, xy) in enumerate(points):
        c, r = spec.to_cell(np.asarray(xy)[None, :])[0]
        if not (0 <= c < spec.width and 0 <= r < spec.height):
            continue
        unseen = unseen or not known[layer][r, c]
        if unseen and all(np.hypot(*(np.asarray(xy) - s)) >= min_move for s in sweeps):
            after.append((i, clearance[r, c]))
    for wanted in room:
        for i, free in after:
            if free >= wanted:
                return i
    return None


def resample(segments, step=0.1):
    out = []
    for layer, points in segments:
        points = [np.asarray(p, dtype=float) for p in points]
        out.append((layer, points[0]))
        for a, b in zip(points, points[1:]):
            n = max(1, int(math.ceil(np.linalg.norm(b - a) / step)))
            out += [(layer, a + (b - a) * k / n) for k in range(1, n + 1)]
    return out


class CourseMission(WindowMission):
    # The drone's only position comes from its lidar and IMU: lidar on until the touchdown
    LIDAR_OFF = ("LANDED", "HOME")

    def __init__(self):
        super().__init__()
        p = self.declare_parameter
        p("lift", 1.2)  # m above the start, first height
        p("pad_world", [1.3, 0.0, 0.0])  # where the arm knows its own white cross to be
        p("start_yaw", 3.1416)  # heading of the map frame in the arm's frame
        self.K = None  # this mission uses the camera
        self.partial = False
        self.climb_from = None  # height to hold until the drone has stopped, then climb
        self.look_points = []
        if self.mode == "explore":
            self.target_xy = self.goal.copy()

    def arm(self):  # starts on a table: nothing to hold before the take-off
        pass

    def approach_z(self):
        return DroneMission.approach_z(self)

    def publish_pose(self, publisher, position, yaw):
        """The arm works in its own frame. It knows where its cross is, and the drone knows how
        far from the cross it stands (camera): no need for the drone's map to be exact."""
        position = np.array(position, dtype=float)
        pad = np.array(self.param("pad_world"), dtype=float)
        d, a = position[:2] - self.land_target[:2], float(self.param("start_yaw"))
        position[0] = pad[0] + math.cos(a) * d[0] - math.sin(a) * d[1]
        position[1] = pad[1] + math.sin(a) * d[0] + math.cos(a) * d[1]
        position[2] = pad[2]
        if publisher is self.tray_pub:  # standing on the table
            position[2] += float(self.param("rest_height")) + float(self.param("tray_offset_z"))
        super().publish_pose(publisher, position, yaw + a)

    # ------------------------------------------------------------- scan and plan
    def set_state(self, state, publish=True):
        if state == "DESCEND" and self.partial:
            state = "SCAN"
            self.target = self.position().copy()
        self.climb_from = None
        if state == "CLIMB" and self.state == "NAV":
            self.climb_from = float(self.position()[2])
        DroneMission.set_state(self, state, publish)

    def clear_spot(self, room=1.0):
        """Where to sweep: here, or the nearest place with nothing within `room` at any height.
        The maps now have the back of the wall just crossed, which the plan did not know."""
        spec, pos = self.layer_spec, self.position()
        solid = np.any(self.layers, axis=0)
        dist = cv2.distanceTransform((~solid).astype(np.uint8), cv2.DIST_L2, 5) * spec.resolution
        rows, cols = np.nonzero(dist >= room)
        if len(rows) == 0:
            return pos[:2].copy()
        xy = spec.origin + (np.stack([cols, rows], axis=1) + 0.5) * spec.resolution
        away = np.hypot(xy[:, 0] - pos[0], xy[:, 1] - pos[1])
        k = int(np.argmin(away))
        return pos[:2].copy() if away[k] < 0.15 or away[k] > 2.0 else xy[k]

    def start_sweep(self):
        first = not self.sweeps
        super().start_sweep()
        low = self.position()[2] if first else self.heights[0]  # first: the station is below
        self.sweep_ends = [self.heights[-1], low]
        self.progress = (self.position()[2], self.now())

    def way_is_free(self, up):
        """Nothing in the next 0.8 m above or below, in the maps as they are now. (The lidar
        sees at most 15 deg up and 45 deg down, never straight above or below.)"""
        z, d = self.position()[2], 1.0 if up else -1.0
        return self.column_free(self.layers, self.heights, float(self.param("band_half")),
                                self.layer_spec, self.position()[:2], z + 0.35 * d, z + 0.8 * d,
                                float(self.param("robot_radius")))

    def sweep_step(self, elapsed):
        z, end, t = self.position()[2], self.sweep_ends[0], self.now()
        if abs(z - self.progress[0]) > 0.1:
            self.progress = (z, t)
        stuck = t - self.progress[1] > 5.0
        first = len(self.sweeps) == 1  # the only thing near is the station, below
        if abs(end - z) > 0.4 and (stuck or (not first and not self.way_is_free(end > z))):
            self.get_logger().info("Sweep turned at {:.1f} m: {} {}".format(
                z, "cannot move" if stuck else "something", "up" if end > z else "down"))
            self.sweep_ends[0] = z
            self.target[2] = z
            self.progress = (z, t)
        super().sweep_step(elapsed)

    def finish_plan(self):
        """Choose the way, then fly it only as far as the map goes."""
        results = self.comparison["results"]
        DroneMission.finish_plan(self)
        single = next((r for r in results if r[1] is not None and r[0] == self.leg_layer), None)
        if single is not None:
            segments = [(single[0], single[2])]
        elif self.route is not None:
            segments = self.route
        else:
            self.pieces = []  # nothing: FAILED, or another viewpoint
            point = self.next_viewpoint() if len(self.sweeps) < int(self.param("max_sweeps")) else None
            if point is None:
                self.get_logger().error("No way to the target")
                return
            self.get_logger().info("No way yet: sweeping again from ({:.1f}, {:.1f})".format(*point))
            self.leg_layer = len(self.heights) // 2
            self.pieces, self.piece, self.partial = [(self.leg_layer, point)], 0, True
            return
        self.partial = False
        if self.mode == "map":
            return
        points = resample(segments)
        kernel = np.ones((7, 7), dtype=np.uint8)  # the rays leave small gaps: 0.3 m
        known = [cv2.dilate(f.astype(np.uint8), kernel) > 0 for f in self.layers_free]
        solid = np.any(self.layers, axis=0)
        clear = cv2.distanceTransform((~solid).astype(np.uint8), cv2.DIST_L2, 5) * self.layer_spec.resolution
        stop = cut_path(points, known, clear, self.layer_spec, self.sweeps)
        if stop is None:
            self.get_logger().info("The whole way is known")
            return
        self.partial = True
        self.pieces, self.piece = [], 0
        for layer, xy in points[:stop + 1]:
            if self.pieces and self.pieces[-1][0] == layer:
                self.pieces[-1] = (layer, xy)
            else:
                self.pieces.append((layer, xy))
        self.leg_layer = self.pieces[0][0]
        self.get_logger().info("Known up to ({:.1f}, {:.1f}): flying there to look further, ".format(
            *points[stop][1]) + " -> ".join("z {:.1f} to ({:.1f}, {:.1f})".format(
                self.heights[i], *xy) for i, xy in self.pieces))

    def publish_route(self, segments):
        self.route = [(layer, list(points)) for layer, points in segments]
        super().publish_route(segments)

    def compare_step(self):
        self.route = None
        return super().compare_step()

    # ------------------------------------------------------------------- states
    def enter_search(self):
        """Above the target as known so far; the camera may already have seen the cross."""
        if self.pad_stamp is not None and self.now() - self.pad_stamp < 1.0:
            self.target_xy = np.array(self.pad_world[:2], dtype=float)
        self.look_points = [self.target_xy + 0.45 * np.array([math.cos(a), math.sin(a)])
                            for a in np.arange(0, 2 * math.pi, math.pi / 3)]
        self.looking_since = self.now()
        super().enter_search()

    def step(self):
        if self.odom is None:
            return
        t = self.now()
        elapsed = t - self.state_start
        if self.state == "WAIT":
            if self.layer_spec is None or not self.maps_ready() or self.K is None:
                return
            if self.plan_costmap is None:
                if int(round(elapsed * 20)) % 40 == 0:
                    self.publish_plan_map(np.zeros((self.layer_spec.height, self.layer_spec.width)))
                self.get_logger().info("Waiting for the height planner", throttle_duration_sec=5.0)
            elif self.nav.server_is_ready() and elapsed > float(self.param("start_delay")):
                pos = self.position()
                self.home_xy = pos[:2].copy()
                self.hold_yaw_here()
                self.get_logger().info("Ready: {:.2f} m above the floor (lidar)".format(pos[2]))
                # Lift before planning: from the table every height looks blocked by the table
                self.target_kind = "white"
                self.target = pos + np.array([0.0, 0.0, float(self.param("lift"))])
                self.set_state("LIFT")
        elif self.state == "LIFT":
            if elapsed < 1.0:
                self.enable_pub.publish(Bool(data=True))
            if abs(self.fly_to(self.target)[2]) < 0.1:
                if self.mode == "map":
                    self.start_leg("white", self.target_xy)
                else:
                    self.start_sweep()
        elif self.state == "SWEEP":
            self.sweep_step(elapsed)
        elif self.state == "SWEEP_END":
            self.fly_to(self.target)
            if t > self.settled_at:
                self.start_leg(self.target_kind, self.target_xy)
        elif self.state == "SCAN":
            if elapsed < 2.5:  # the maps with the back of the wall are on their way
                self.target = np.array([*self.target[:2], self.heights[self.leg_layer]])
                self.fly_to(self.target)
                self.spot = None
                return
            if self.spot is None:
                self.spot = self.clear_spot()
                self.target = np.array([*self.spot, self.heights[self.leg_layer]])
            if np.linalg.norm(self.fly_to(self.target)[:2]) < 0.1 or elapsed > 12.0:
                self.start_sweep()
        elif self.state == "CLIMB" and not self.pieces:
            self.set_state("FAILED")
        elif self.state == "CLIMB" and elapsed < 3.0 and self.climb_from is not None:
            # Nav2 hands over 0.3 m before the point, still flying: first stop there, or the
            # drone climbs while it slides towards the wall
            err = self.fly_to(np.array([*self.target[:2], self.climb_from]))
            v = self.odom.twist.twist.linear
            if np.linalg.norm(err[:2]) < 0.15 and math.hypot(v.x, v.y) < 0.3:
                self.climb_from = None
        elif self.state == "FAILED":
            self.fly_to(self.position() if self.target is None else self.target)
        elif self.state == "SEARCH" and t - self.looking_since > 2.0 \
                and (self.pad_stamp is None or t - self.pad_stamp > 1.0):
            if not self.look_points:
                self.get_logger().error("The camera does not see the cross")
                self.set_state("FAILED")
                return
            self.target = np.array([*self.look_points.pop(0), self.target[2]])
            self.looking_since = t
            self.fly_to(self.target)
        else:
            DroneMission.step(self)


def main(args=None):
    rclpy.init(args=args)
    node = CourseMission()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
