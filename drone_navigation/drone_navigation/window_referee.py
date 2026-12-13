"""Referee of the window test: the only node that knows the true position and the wall.

It never talks to the drone. It compares the true pose (Gazebo) with the drone's own estimate
(TF map -> base_link), checks where the drone crosses the plane of the wall and how close it
gets to the edges of the window, and prints "REFEREE ..." lines. Samples go to csv (if set).
"""

import math

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

from drone_navigation.common import quat_to_matrix

# Envelope of the drone around base_link: propeller tips, landing feet, lidar top.
RADIUS, BELOW, ABOVE = 0.40, 0.055, 0.11


class Referee(Node):
    def __init__(self):
        super().__init__("referee")
        p = self.declare_parameter
        p("start", [-6.0, -1.5, 0.0])  # x, y, yaw of the map frame in the world
        p("goal", [12.0, 0.0])  # in the map frame, as given to the drone
        p("window", [2.0, 2.1, 1.6, 1.2])  # y, z of the centre, width, height
        p("wall_half", 0.1)
        p("csv", "")
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.start, self.window = list(g("start")), list(g("window"))
        self.wall_half = float(g("wall_half"))
        self.goal = self.to_world(np.array(g("goal"), dtype=float))
        self.csv = open(g("csv"), "w") if g("csv") else None
        if self.csv:
            self.csv.write("t,x,y,z,est_x,est_y,est_z\n")
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.true = None
        self.t0 = None
        self.last_side = None
        self.margin = math.inf  # smallest distance to the window frame
        self.errors = []
        self.length = 0.0
        self.crossings = 0
        self.create_subscription(Odometry, "/quadcopter/odom", self.on_odom, 50)
        self.create_subscription(String, "/quadcopter/mission_state", self.on_state, 10)
        self.create_timer(0.2, self.sample)

    def to_world(self, xy):
        c, s = math.cos(self.start[2]), math.sin(self.start[2])
        return np.array([self.start[0] + c * xy[0] - s * xy[1],
                         self.start[1] + s * xy[0] + c * xy[1]])

    def say(self, text):
        self.get_logger().info("REFEREE " + text)

    def on_odom(self, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        new = np.array([p.x, p.y, p.z])
        if self.true is not None:
            self.length += float(np.linalg.norm(new - self.true))
        self.true = new
        wy, wz, width, height = self.window
        if abs(p.x) < self.wall_half + RADIUS:
            # half width of the envelope where it meets the wall; tilt raises / lowers the tips
            gap = max(abs(p.x) - self.wall_half, 0.0)
            half = math.sqrt(RADIUS ** 2 - gap ** 2)
            tilt = RADIUS * math.sqrt(max(0.0, 1.0 - quat_to_matrix(q.x, q.y, q.z, q.w)[2][2] ** 2))
            margin = min(width / 2 - abs(p.y - wy) - half,
                         p.z - max(BELOW, tilt) - (wz - height / 2),
                         wz + height / 2 - p.z - max(ABOVE, tilt))
            self.margin = min(self.margin, margin)
        side = p.x > 0
        if self.last_side is not None and side != self.last_side:
            self.crossings += 1
            inside = abs(p.y - wy) < width / 2 and abs(p.z - wz) < height / 2
            self.say("wall plane crossed {} the window at y {:.2f} z {:.2f} (window centre y {:.2f} "
                     "z {:.2f})".format("THROUGH" if inside else "OUTSIDE", p.y, p.z, wy, wz))
        self.last_side = side

    def estimate(self):
        try:
            t = self.tf.lookup_transform("map", "quadcopter/base_link", Time()).transform.translation
        except TransformException:
            return None
        return np.array([*self.to_world(np.array([t.x, t.y])), t.z])

    def sample(self):
        est = self.estimate()
        if est is None or self.true is None:
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.t0 is None:
            self.t0 = now
            self.say(f"true start height {self.true[2]:.2f} m, the drone's estimate {est[2]:.2f} m")
        e = est - self.true
        self.errors.append((np.hypot(e[0], e[1]), abs(e[2])))
        if self.csv:
            self.csv.write(",".join(f"{v:.3f}" for v in (now - self.t0, *self.true, *est)) + "\n")
            self.csv.flush()

    def on_state(self, msg):
        if msg.data not in ("reached", "failed") or not self.errors:
            return
        e = np.array(self.errors)
        now = self.get_clock().now().nanoseconds * 1e-9
        self.say(f"mission {msg.data.upper()} after {now - self.t0:.0f} s, {self.length:.1f} m flown, "
                 f"{self.crossings} crossing(s) of the wall")
        self.say("true distance from the goal {:.2f} m; smallest distance from the window frame "
                 "{}".format(float(np.linalg.norm(self.true[:2] - self.goal)),
                             "{:.2f} m{}".format(self.margin, "" if self.margin > 0 else " (TOUCHED)")
                             if math.isfinite(self.margin) else "not measured"))
        self.say("localization error x,y mean {:.3f} max {:.3f} m; height mean {:.3f} max {:.3f} m"
                 .format(e[:, 0].mean(), e[:, 0].max(), e[:, 1].mean(), e[:, 1].max()))


def main(args=None):
    rclpy.init(args=args)
    node = Referee()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
