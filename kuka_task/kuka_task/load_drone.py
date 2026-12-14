"""Load the red cube onto the quadcopter once it has landed on its pad.

  1. wait until the drone reports "landed" on /quadcopter/mission_state, and read the
     world pose of its payload tray from /quadcopter/tray_pose (both latched topics,
     published by delivery_mission/drone_mission after it centred on the white cross
     with its camera)
     (meanwhile the arm is already at home with the gripper open)
  2. switch the overhead camera on (camera_enable_topic, if set) and pick the cube by vision
     (PickCube.pick: pre-grasp, visual correction, descend, close, weld, lift, check). If it
     fails, back home and again, up to pick_attempts times
  3. carry the cube above the tray, descend until it is place_clearance above the
     tray floor, release the gripper weld, open the fingers (the cube drops onto
     the tray), and weld the cube to the drone with its own detachable joint
  4. go up and back home in one move, and check with the camera that the cube lies on
     the tray

The result is published on /delivery/state ("loaded" or "failed", latched) when the arm is
back home, out of the way of the drone's take-off.
"""

import threading
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, Empty, String

from kuka_task.pick_cube import PickCube


class LoadDrone(PickCube):
    def move(self, position, yaw, duration=0.0, label=""):
        """PickCube.move with a recovery for planner aborts.

        The Cartesian planner rejects a straight line when its IK residual exceeds 1 mm
        anywhere along it; a long move can occasionally trip that check from a slightly
        different start state. Retry once, then split the move at its midpoint.
        """
        if super().move(position, yaw, duration, label):
            return True
        time.sleep(0.5)
        self.get_logger().warning(f"[{label}] retrying the move")
        if super().move(position, yaw, duration, label + " retry"):
            return True
        with self.lock:
            tcp = None if self.tcp is None else self.tcp.copy()
        if tcp is None:
            return False
        mid = 0.5 * (tcp + np.asarray(position, dtype=float))
        mid[2] = max(mid[2], float(position[2]))
        self.get_logger().warning(f"[{label}] going through a midpoint")
        return (super().move(mid, yaw, 0.0, label + " via") and
                super().move(position, yaw, duration, label + " final"))

    def __init__(self):
        super().__init__()
        self.get_logger().info("Load-drone task: the pick starts when the drone has landed")
        p = self.declare_parameter
        p("drone_state_topic", "/quadcopter/mission_state")
        p("tray_pose_topic", "/quadcopter/tray_pose")
        p("drone_attach_topic", "/quadcopter/payload/attach")
        p("drone_attach_state_topic", "/quadcopter/payload/attach_state")
        p("delivery_state_topic", "/delivery/state")
        p("cube_size", 0.04)
        p("place_clearance", 0.008)  # cube bottom above the tray floor when released
        p("preplace_height", 0.20)
        p("pick_attempts", 3)
        p("camera_enable_topic", "")  # std_msgs/Bool: camera on only while the arm works
        p("drone_timeout", 600.0)  # s (wall clock) to wait for the landing
        p("place_tolerance", 0.03)  # m, cube (vision) to tray centre after the release

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.drone_state = None
        self.tray_world = None
        self.drone_attach_state = None
        self.create_subscription(String, self.param("drone_state_topic"),
                                 self.on_drone_state, latched)
        self.create_subscription(PoseStamped, self.param("tray_pose_topic"),
                                 self.on_tray_pose, latched)
        self.create_subscription(String, self.param("drone_attach_state_topic"),
                                 self.on_drone_attach_state, 10)
        topic = self.param("camera_enable_topic")
        self.camera_pub = self.create_publisher(Bool, topic, latched) if topic else None
        self.camera(False)
        self.drone_attach_pub = self.create_publisher(Empty, self.param("drone_attach_topic"), 10)
        self.result_pub = self.create_publisher(String, self.param("delivery_state_topic"), latched)

    def on_drone_state(self, msg):
        if msg.data != self.drone_state:
            self.get_logger().info(f"Drone mission state: {msg.data}")
        self.drone_state = msg.data

    def on_tray_pose(self, msg):
        p = msg.pose.position
        self.tray_world = np.array([p.x, p.y, p.z])

    def on_drone_attach_state(self, msg):
        self.drone_attach_state = msg.data
        self.get_logger().info(f"Drone payload joint: {msg.data}")

    def tray_in_base(self):
        class _P:  # to_base() takes a geometry_msgs-like point
            pass
        point = _P()
        point.x, point.y, point.z = self.tray_world
        return self.to_base(point)

    def camera(self, on):
        if self.camera_pub is not None:
            self.camera_pub.publish(Bool(data=on))

    def give_up(self, reason):
        """Out of the drone's way first: it takes off after "failed"."""
        yaw = float(self.param("grasp_yaw")) - float(self.param("robot_yaw"))
        with self.lock:
            tcp = None if self.tcp is None else self.tcp.copy()
        home = np.array(self.param("home_position"), dtype=float)
        if tcp is not None and np.linalg.norm(tcp - home) > 0.02:
            self.move(np.array([tcp[0], tcp[1], max(tcp[2], 0.3)]), yaw, label="up")
            if not self.move(home, yaw, label="home"):
                self.get_logger().error("The arm is not at home: the drone must not take off")
                reason += ", arm stuck near the drone"
                self.camera(False)
                self.get_logger().info(f"DELIVERY LOADING RESULT: FAILURE ({reason})")
                return False  # nothing published: the drone stays where it is
        return self.finish(False, reason)

    def pick_with_retries(self):
        attempts = int(self.param("pick_attempts"))
        for k in range(1, attempts + 1):
            if self.pick():
                return True
            self.get_logger().warning(f"Pick attempt {k} of {attempts} failed")
            if k < attempts:
                self.detach_pub.publish(Empty())
                if not self.prepare():
                    return False
        return False

    def finish(self, ok, reason):
        self.camera(False)
        self.get_logger().info(f"DELIVERY LOADING RESULT: {'SUCCESS' if ok else 'FAILURE'} ({reason})")
        self.result_pub.publish(String(data="loaded" if ok else "failed"))
        return ok

    # ----------------------------------------------------------------- sequence
    def run(self):
        if not self.prepare():
            self.get_logger().warning("The arm is not ready yet: trying again after the landing")
        self.get_logger().info("Waiting for the drone to land on its pad")
        start, camera_on = time.monotonic(), False
        while rclpy.ok() and not (self.drone_state == "landed" and self.tray_world is not None):
            if self.drone_state == "failed":
                return self.finish(False, "the drone could not land on the pad")
            if time.monotonic() - start > float(self.param("drone_timeout")):
                return self.finish(False, "timeout waiting for the drone")
            if self.drone_state == "land" and not camera_on:
                camera_on = True  # already, so that it runs when the drone is down
                self.camera(True)
            time.sleep(0.05)
        if not rclpy.ok():
            return False
        self.get_logger().info(
            "Drone landed, tray at ({:.3f}, {:.3f}, {:.3f}) (world): starting the pick".format(
                *self.tray_world))

        self.camera(True)
        if not self.pick_with_retries():
            return self.give_up("pick failed")

        yaw = float(self.param("grasp_yaw")) - float(self.param("robot_yaw"))
        tray = self.tray_in_base()
        cube_center_z = tray[2] + 0.5 * float(self.param("cube_size")) + float(self.param("place_clearance"))
        place = np.array([tray[0], tray[1], cube_center_z + float(self.param("grasp_height_offset"))])
        above = place + np.array([0.0, 0.0, float(self.param("preplace_height"))])

        if not self.move(above, yaw, label="above tray"):
            return self.give_up("could not reach the pre-place pose")
        if not self.move(place, yaw, self.param("approach_duration"), label="lower onto tray"):
            return self.give_up("could not lower the cube")

        if self.param("use_detachable_joint"):
            self.get_logger().info("Releasing the cube from the gripper")
            self.detach_pub.publish(Empty())
            time.sleep(0.2)
        self.gripper(self.param("gripper_open"), "release")
        settled = self.sim_now() + 0.3  # cube settles on the tray floor
        while rclpy.ok() and self.sim_now() < settled:
            time.sleep(0.02)

        self.get_logger().info("Welding the cube to the drone tray")
        self.drone_attach_state = None
        self.drone_attach_pub.publish(Empty())
        waited = time.monotonic()
        while self.drone_attach_state != "attached" and time.monotonic() - waited < 3.0:
            time.sleep(0.02)

        # Almost straight up (home is 9 cm behind the tray, across the fingers' plane)
        home = np.array(self.param("home_position"), dtype=float)
        if not self.move(home, yaw, label="home"):
            return self.give_up("could not retreat")

        cube = self.averaged("cube_samples", self.param("vision_window"), 20.0)
        if cube is None:
            return self.finish(self.drone_attach_state == "attached",
                               "cube not visible after placing; drone joint "
                               f"{self.drone_attach_state}")
        tray = self.tray_in_base()
        offset = np.linalg.norm(cube[:2] - tray[:2])
        height = cube[2] - tray[2]
        ok = offset < float(self.param("place_tolerance")) and abs(height - 0.5 * float(self.param("cube_size"))) < 0.02
        return self.finish(ok, f"cube {offset * 1000:.0f} mm from the tray centre, "
                               f"{height * 1000:.0f} mm above the tray floor, drone joint "
                               f"{self.drone_attach_state}")


def main(args=None):
    rclpy.init(args=args)
    node = LoadDrone()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    spinner = threading.Thread(target=executor.spin, daemon=True)
    spinner.start()
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
