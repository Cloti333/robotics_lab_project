"""Load the red cube onto the quadcopter once it has landed on its pad.

  1. wait until the drone reports "landed" on /quadcopter/mission_state, and read the
     world pose of its payload tray from /quadcopter/tray_pose (both latched topics,
     published by delivery_mission/drone_mission after it centred on the white cross
     with its camera)
  2. vision-guided pick of the cube (the PickCube sequence: home, vision, open,
     pre-grasp, visual correction, descend, close, weld, lift, success check)
  3. carry the cube above the tray, descend until it is place_clearance above the
     tray floor, release the gripper weld, open the fingers (the cube drops onto
     the tray), and weld the cube to the drone with its own detachable joint
  4. retreat upwards, go back home, and check with the camera that the cube lies on
     the tray

The result is published on /delivery/state ("loaded" or "failed", latched).
"""

import threading
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Empty, String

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

    def finish(self, ok, reason):
        self.get_logger().info(f"DELIVERY LOADING RESULT: {'SUCCESS' if ok else 'FAILURE'} ({reason})")
        self.result_pub.publish(String(data="loaded" if ok else "failed"))
        return ok

    # ----------------------------------------------------------------- sequence
    def run(self):
        self.get_logger().info("Waiting for the drone to land on its pad")
        start = time.monotonic()
        while rclpy.ok() and not (self.drone_state == "landed" and self.tray_world is not None):
            if self.drone_state == "failed":
                return self.finish(False, "the drone could not land on the pad")
            if time.monotonic() - start > float(self.param("drone_timeout")):
                return self.finish(False, "timeout waiting for the drone")
            time.sleep(0.2)
        if not rclpy.ok():
            return False
        self.get_logger().info(
            "Drone landed, tray at ({:.3f}, {:.3f}, {:.3f}) (world): starting the pick".format(
                *self.tray_world))

        if not super().run():
            return self.finish(False, "pick failed")

        yaw = float(self.param("grasp_yaw")) - float(self.param("robot_yaw"))
        tray = self.tray_in_base()
        cube_center_z = tray[2] + 0.5 * float(self.param("cube_size")) + float(self.param("place_clearance"))
        place = np.array([tray[0], tray[1], cube_center_z + float(self.param("grasp_height_offset"))])
        above = place + np.array([0.0, 0.0, float(self.param("preplace_height"))])

        if not self.move(above, yaw, label="above tray"):
            return self.finish(False, "could not reach the pre-place pose")
        if not self.move(place, yaw, self.param("approach_duration"), label="lower onto tray"):
            return self.finish(False, "could not lower the cube")

        if self.param("use_detachable_joint"):
            self.get_logger().info("Releasing the cube from the gripper")
            self.detach_pub.publish(Empty())
            time.sleep(0.2)
        self.gripper(self.param("gripper_open"), "release")
        time.sleep(1.0)  # cube settles on the tray floor

        self.get_logger().info("Welding the cube to the drone tray")
        self.drone_attach_state = None
        self.drone_attach_pub.publish(Empty())
        waited = time.monotonic()
        while self.drone_attach_state != "attached" and time.monotonic() - waited < 3.0:
            time.sleep(0.1)

        if not self.move(above, yaw, self.param("approach_duration"), label="retreat"):
            return self.finish(False, "could not retreat")
        home = np.array(self.param("home_position"), dtype=float)
        self.move(home, yaw, label="home")

        cube = self.averaged("cube_samples", 0.5, 20.0)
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
