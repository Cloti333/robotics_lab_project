"""Referee of the obstacle course: knows the true pose and every box, only measures.

Prints "REFEREE ..." lines: each wall crossing (which opening, at what height, distance from
its edges), the smallest distance from anything solid, landings, localization errors. Never
talks to the drone.
"""

import math

import numpy as np
import rclpy
import yaml
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

from drone_navigation.common import yaw_of_quat

RADIUS, BELOW, ABOVE = 0.40, 0.055, 0.11  # drone envelope around base_link


def clearance(p, boxes):
    """Distance of the drone's envelope (upright cylinder) from each box (N x 6), < 0: touching."""
    d = np.maximum(np.abs(p[:2] - boxes[:, :2]) - boxes[:, 3:5] / 2, 0.0)
    side = np.hypot(d[:, 0], d[:, 1]) - RADIUS
    up = (p[2] - BELOW) - (boxes[:, 2] + boxes[:, 5] / 2)
    down = (boxes[:, 2] - boxes[:, 5] / 2) - (p[2] + ABOVE)
    vertical = np.maximum(up, down)
    return np.where((side > 0) & (vertical > 0), np.hypot(side, vertical), np.maximum(side, vertical))


class Referee(Node):
    def __init__(self):
        super().__init__("referee")
        p = self.declare_parameter
        p("course", "")
        p("start", [21.8, 0.0, 3.1416])  # world x, y, yaw of the map frame
        p("pad", [1.3, 0.0])
        p("csv", "")
        p("truth_topic", "/quadcopter/odom")
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        with open(g("course")) as f:
            course = yaml.safe_load(f)
        self.floor = course["floor_z"]
        self.boxes = np.array(course["boxes"], dtype=float)
        self.openings = course["openings"]
        self.start, self.pad = list(g("start")), np.array(g("pad"), dtype=float)
        self.csv = open(g("csv"), "w") if g("csv") else None
        if self.csv:
            self.csv.write("t,x,y,z,est_x,est_y,est_z,yaw\n")
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.true = None
        self.yaw = 0.0
        self.t0 = None
        self.margin, self.margin_at = math.inf, None
        self.near = {w["name"]: math.inf for w in self.openings}
        self.length = 0.0
        self.errors = []
        self.sequence = []
        self.create_subscription(Odometry, g("truth_topic"), self.on_odom, 50)
        self.create_subscription(String, "/quadcopter/mission_state", self.on_state, 10)
        self.create_timer(0.2, self.sample)

    def say(self, text):
        self.get_logger().info("REFEREE " + text)

    def on_odom(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        new = np.array([p.x, p.y, p.z - self.floor])
        old, self.true, self.yaw = self.true, new, yaw_of_quat(q.x, q.y, q.z, q.w)
        if old is None:
            return
        self.length += float(np.linalg.norm(new - old))
        c = float(clearance(new, self.boxes).min())
        if c < self.margin:
            self.margin, self.margin_at = c, new.copy()
        for w in self.openings:
            if abs(new[0] - w["x"]) < 1.0:
                self.near[w["name"]] = min(self.near[w["name"]], c)
            elif math.isfinite(self.near[w["name"]]):
                if self.sequence and self.sequence[-1][0] == w["name"]:
                    self.say(f"left the {w['name']} opening, closest to its edges "
                             f"{self.near[w['name']]:.2f} m")
                self.near[w["name"]] = math.inf
            if (old[0] - w["x"]) * (new[0] - w["x"]) < 0:
                ok = abs(new[1] - w["y"]) < w["w"] / 2 and abs(new[2] - w["z"]) < w["h"] / 2
                self.sequence.append((w["name"], round(float(new[2]), 2)))
                self.say("wall '{}' crossed {} its opening, {:.2f} m above the floor (opening "
                         "centre {:.2f} m)".format(w["name"], "THROUGH" if ok else "OUTSIDE",
                                                   new[2], w["z"]))

    def estimate(self):
        try:
            tf = self.tf.lookup_transform("map", "quadcopter/base_link", Time()).transform
        except TransformException:
            return None
        t, q = tf.translation, tf.rotation
        self.est_yaw = yaw_of_quat(q.x, q.y, q.z, q.w) + self.start[2]
        c, s = math.cos(self.start[2]), math.sin(self.start[2])
        return np.array([self.start[0] + c * t.x - s * t.y, self.start[1] + s * t.x + c * t.y, t.z])

    def sample(self):
        est = self.estimate()
        if est is None or self.true is None:
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.t0 is None:
            self.t0 = now
            self.say(f"start height {self.true[2]:.2f} m above the floor, the drone's estimate "
                     f"{est[2]:.2f} m")
        e = est - self.true
        turn = math.remainder(self.est_yaw - self.yaw, 2 * math.pi)
        self.errors.append((np.hypot(e[0], e[1]), abs(e[2]), abs(math.degrees(turn))))
        if self.csv:
            self.csv.write(",".join(f"{v:.3f}" for v in (now - self.t0, *self.true, *est, self.yaw)) + "\n")
            self.csv.flush()

    def on_state(self, msg):
        if self.t0 is None:
            return
        now = self.get_clock().now().nanoseconds * 1e-9 - self.t0
        if msg.data == "landed":
            self.say("landed {:.0f} mm from the white cross after {:.0f} s".format(
                1000 * np.linalg.norm(self.true[:2] - self.pad), now))
        if msg.data not in ("home", "failed"):
            return
        e = np.array(self.errors)
        self.say(f"mission {msg.data.upper()} after {now:.0f} s, {self.length:.1f} m flown")
        if msg.data == "home":
            self.say("landed {:.0f} mm from the green cross".format(
                1000 * np.linalg.norm(self.true[:2] - np.array(self.start[:2]))))
        self.say("openings crossed: " + ", ".join(f"{n} at {z:.2f} m" for n, z in self.sequence))
        if self.margin_at is not None:
            self.say("smallest distance from an obstacle {:.2f} m{} at ({:.1f}, {:.1f}, {:.1f})".format(
                self.margin, "" if self.margin > 0 else " (TOUCHED)", *self.margin_at))
        self.say("localization error x,y mean {:.3f} max {:.3f} m; height mean {:.3f} max {:.3f} m; "
                 "heading mean {:.2f} max {:.2f} deg".format(*(f(e[:, i]) for i in range(3)
                                                              for f in (np.mean, np.max))))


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
