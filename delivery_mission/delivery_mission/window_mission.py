"""Reach a point on the other side of a wall that has only a window. Base of course_mission.

The drone knows neither its position in the building, nor its height, nor that there is a
wall. It is given a goal in x, y relative to its start. It reuses the flight code of
drone_mission (Nav2 legs, comparison of the heights, climbs); only the states differ:

  WAIT     until the lidar has measured the floor and Nav2 is ready
  SWEEP    vertical sweep over all the flight heights: builds the map of every layer
  PLAN     Nav2 plans at every height, the shortest 3D path wins (drone_mission)
  CLIMB, NAV
  ARRIVED  last centimetres to the goal, then REACHED (maps saved)
If no height has a path, the drone flies to another viewpoint on its side, sweeps again and
plans again (max_sweeps). It never flies a path that its map does not allow.
All the poses come from TF (map -> base_link): slam_toolbox for x, y, yaw, lidar for z.
"""

import math

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from rclpy.clock import Clock, ClockType
from rclpy.time import Time
from std_msgs.msg import Bool
from tf2_ros import Buffer, TransformException, TransformListener

from delivery_mission.drone_mission import DroneMission, quat_to_matrix, yaw_of


class WindowMission(DroneMission):
    def __init__(self):
        super().__init__()
        p = self.declare_parameter
        p("goal", [12.0, 0.0])  # x, y in the map frame (= start pose)
        p("sweep_speed", 0.35)  # m/s
        p("sweep_wait", 3.0)  # s after a sweep: the last layer maps are on their way
        p("sweep_yaw", 0.15)  # rad, slow swing that fills the gaps between the lidar columns
        p("max_sweeps", 4)
        self.K = np.eye(3)  # no camera in this test
        self.goal = np.array(self.param("goal"), dtype=float)
        self.target_kind = "goal"
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.sweeps = []  # xy of the sweeps done
        self.sweep_ends = []
        self.relocating = False
        # Hover from the first physics step: this timer runs on the wall clock, because the
        # simulation is still paused when the drone is spawned in the air.
        self.wall_timer = self.create_timer(0.1, self.arm,
                                            clock=Clock(clock_type=ClockType.STEADY_TIME))

    def arm(self):
        if self.state == "WAIT" and self.odom is None:
            self.enable_pub.publish(Bool(data=True))
            self.cmd_pub.publish(Twist())

    # ------------------------------------------------- poses in the map frame
    def on_odom(self, msg):
        """Estimated odometry (x, y drifting) -> map frame, with the SLAM correction."""
        try:
            tf = self.tf.lookup_transform("map", "quadcopter/odom", Time()).transform
        except TransformException:
            return
        yaw = yaw_of(tf.rotation)
        c, s = math.cos(yaw), math.sin(yaw)
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        p.x, p.y = (tf.translation.x + c * p.x - s * p.y, tf.translation.y + s * p.x + c * p.y)
        ch, sh = math.cos(yaw / 2), math.sin(yaw / 2)
        q.x, q.y, q.z, q.w = (ch * q.x - sh * q.y, ch * q.y + sh * q.x,
                              ch * q.z + sh * q.w, ch * q.w - sh * q.z)
        self.odom = msg

    def approach_z(self):
        """The height at the goal is free: whatever height is being looked at."""
        if self.comparison is not None:
            return self.heights[max(self.comparison["index"], 0)]
        if self.leg_layer is not None:
            return self.heights[self.leg_layer]
        return self.position()[2]

    # ---------------------------------------------------------------- states
    def set_state(self, state, publish=True):
        super().set_state("ARRIVED" if state == "DESCEND" else state, publish)

    def start_sweep(self):
        pos = self.position()
        self.sweeps.append(pos[:2].copy())
        low, high = self.heights[0], self.heights[-1]
        # the nearer end first
        self.sweep_ends = [low, high] if pos[2] - low < high - pos[2] else [high, low]
        self.target = pos.copy()
        self.yaw_sweep = self.yaw_ref
        self.get_logger().info("Sweep {} at ({:.1f}, {:.1f}), from {:.2f} m: to {:.1f} m, then to {:.1f} m"
                               .format(len(self.sweeps), *pos, *self.sweep_ends))
        self.set_state("SWEEP")

    def sweep_step(self, elapsed):
        end = self.sweep_ends[0]
        step = float(self.param("sweep_speed")) * 0.05
        self.target[2] += float(np.clip(end - self.target[2], -step, step))
        self.yaw_ref = self.yaw_sweep + float(self.param("sweep_yaw")) * math.sin(elapsed * 0.8)
        self.fly_to(self.target)
        if abs(self.position()[2] - end) < 0.08:
            self.sweep_ends.pop(0)
            if not self.sweep_ends:
                self.yaw_ref = self.yaw_sweep
                self.settled_at = self.now() + float(self.param("sweep_wait"))
                self.set_state("SWEEP_END", publish=False)

    def finish_plan(self):
        results = self.comparison["results"]
        super().finish_plan()
        single = any(r[1] is not None for r in results)
        route = len(self.pieces) > 1 or single
        self.relocating = False
        if route:
            return
        # No way through in the map yet: look from somewhere else.
        point = self.next_viewpoint() if len(self.sweeps) < int(self.param("max_sweeps")) else None
        if point is None:
            self.get_logger().error("No way to the goal and no other place to look from")
            self.leg_layer = int(np.argmin([abs(h - self.position()[2]) for h in self.heights]))
            self.pieces, self.relocating = [], True
            return
        self.leg_layer = len(self.heights) // 2
        self.approach_xy = point
        self.pieces, self.piece, self.relocating = [(self.leg_layer, point)], 0, True
        self.get_logger().info("No way through yet: sweeping again from ({:.1f}, {:.1f})".format(*point))

    def next_viewpoint(self):
        """Reachable cell, free at every height and seen free, nearest to the goal and at
        least 2 m from the earlier sweeps."""
        spec = self.layer_spec
        blocked = np.any(self.layers, axis=0)
        r = int(math.ceil((float(self.param("robot_radius")) + 0.4) / spec.resolution))
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * r + 1, 2 * r + 1))
        free = (cv2.dilate(blocked.astype(np.uint8), kernel) == 0) \
            & self.layers_free[len(self.heights) // 2]
        _, labels = cv2.connectedComponents(free.astype(np.uint8))
        c, w = spec.to_cell(self.position()[None, :2])[0], 8
        near = labels[max(c[1] - w, 0):c[1] + w + 1, max(c[0] - w, 0):c[0] + w + 1]
        near = near[near > 0]
        if len(near) == 0:
            return None
        rows, cols = np.nonzero(labels == np.bincount(near).argmax())
        xy = spec.origin + (np.stack([cols, rows], axis=1) + 0.5) * spec.resolution
        for s in self.sweeps:
            xy = xy[np.hypot(xy[:, 0] - s[0], xy[:, 1] - s[1]) > 2.0]
        if len(xy) == 0:
            return None
        return xy[np.argmin(np.hypot(xy[:, 0] - self.goal[0], xy[:, 1] - self.goal[1]))]

    def step(self):
        if self.odom is None:
            return
        elapsed = self.now() - self.state_start
        if self.state == "WAIT":
            if self.yaw_ref is None:
                self.hold_yaw_here()
                self.target = self.position().copy()
                self.set_active_layer(int(np.argmin([abs(h - self.target[2]) for h in self.heights])))
            self.fly_to(self.target)
            if self.maps_ready() and self.plan_costmap is None:
                if int(round(elapsed * 20)) % 40 == 0:  # an active height planner shows it back
                    self.publish_plan_map(np.zeros((self.layer_spec.height, self.layer_spec.width)))
                self.get_logger().info("Waiting for the height planner", throttle_duration_sec=5.0)
            elif self.nav.server_is_ready() and self.maps_ready() \
                    and elapsed > float(self.param("start_delay")):
                self.get_logger().info("Ready: {:.2f} m above the floor (lidar)".format(
                    self.position()[2]))
                self.start_sweep()
        elif self.state == "SWEEP":
            self.sweep_step(elapsed)
        elif self.state == "SWEEP_END":
            self.fly_to(self.target)
            if self.now() > self.settled_at:
                self.start_leg("goal", self.goal)
        elif self.state == "ARRIVED":
            if self.relocating:
                if not self.pieces:
                    self.set_state("FAILED")
                else:
                    self.start_sweep()
                return
            self.fly_to(np.array([*self.goal, self.heights[self.leg_layer]]))
            if np.linalg.norm(self.position()[:2] - self.goal) < 0.05 and elapsed > 2.0:
                self.target = np.array([*self.goal, self.heights[self.leg_layer]])
                self.get_logger().info("GOAL REACHED at ({:.2f}, {:.2f}), {:.2f} m above the floor"
                                       .format(*self.position()))
                self.set_state("REACHED")
                self.save_client.call_async(self.Trigger.Request()).add_done_callback(
                    lambda f: self.get_logger().info(f"Maps: {f.result().message}"))
        elif self.state in ("REACHED", "FAILED"):
            self.fly_to(self.target)  # hover
        else:
            if self.state == "PLAN" and self.comparison is None and not self.pieces:
                self.set_state("FAILED")
                return
            super().step()


def main(args=None):
    rclpy.init(args=args)
    node = WindowMission()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
