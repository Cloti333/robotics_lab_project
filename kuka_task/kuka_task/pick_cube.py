"""Vision-guided pick of the red cube.

Sequence (each arm motion is a straight Cartesian line executed by the
/move_to_pose action of the Cartesian planner, tracked by the computed-torque
controller):

  0. release the detachable joint that Fortress creates at startup
  1. move to the observation (home) pose
  2. read /cube/position (vision), averaged over a short window
  3. open the gripper
  4. move above the cube (pre-grasp)
  5. visual correction: compare /gripper/position (vision) with the kinematic TCP and
     cancel the bias between camera and robot frames (eye-to-hand, endpoint closed loop)
  6. descend to the grasp pose
  7. close the gripper, then weld the cube with the detachable joint (optional)
  8. lift
  9. check success: the cube seen by the camera is lifted and lies between the fingers

Success definition: after the lift, the vision cube height exceeds the initial height
by at least half the lift distance, and the cube is within success_radius of the TCP.
"""

import math
import threading
import time

import numpy as np
import rclpy
from control_msgs.action import GripperCommand
from geometry_msgs.msg import PointStamped, PoseStamped
from kuka_interfaces.action import MoveToPose
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Empty, String


def quaternion_down(yaw):
    """TCP z axis pointing down (Ry(pi)), then rotated by yaw about the world z axis."""
    # Quaternion product Rz(yaw) * Ry(pi) = (-sin(yaw/2), cos(yaw/2), 0, 0) in (x, y, z, w).
    half = 0.5 * yaw
    return (-math.sin(half), math.cos(half), 0.0, 0.0)


class PickCube(Node):
    def __init__(self):
        super().__init__("pick_cube")
        p = self.declare_parameter
        p("move_action", "/move_to_pose")
        p("gripper_action", "/gripper_controller/gripper_cmd")
        p("cube_topic", "/cube/position")
        p("gripper_topic", "/gripper/position")
        p("tcp_topic", "/cartesian_planner/tcp_pose")
        p("attach_topic", "/gripper/attach")
        p("detach_topic", "/gripper/detach")
        p("attach_state_topic", "/gripper/attach_state")
        p("base_frame", "base_link")
        # Robot spawn pose in the world (vision works in the world frame).
        p("robot_x", 0.0)
        p("robot_y", 0.0)
        p("robot_yaw", 0.0)
        # Poses (base frame) and grasp geometry.
        p("home_position", [1.21, 0.0, 1.19])
        p("grasp_yaw", -math.pi / 2.0)  # fingers close along world y (camera sees the cube)
        p("pregrasp_height", 0.20)  # m above the cube center
        p("grasp_height_offset", 0.0)  # TCP height above the cube center when grasping
        p("lift_height", 0.25)
        p("approach_duration", 1.0)  # s for the final descent / lift
        # Gripper (Robotiq 2F-85 knuckle angle, rad).
        p("gripper_open", 0.0)
        p("gripper_closed", 0.45)
        p("gripper_max_effort", 30.0)
        # Vision.
        p("vision_window", 0.5)  # s (simulated) covered by the samples to average
        p("vision_samples", 3)  # at least
        p("vision_timeout", 15.0)
        p("visual_correction", True)
        p("max_visual_correction", 0.03)
        p("use_detachable_joint", True)
        p("success_radius", 0.06)
        p("start_delay", 0.5)

        self.move_client = ActionClient(self, MoveToPose, self.param("move_action"))
        self.gripper_client = ActionClient(self, GripperCommand, self.param("gripper_action"))
        self.attach_pub = self.create_publisher(Empty, self.param("attach_topic"), 10)
        self.detach_pub = self.create_publisher(Empty, self.param("detach_topic"), 10)

        self.lock = threading.Lock()
        self.cube_samples = []
        self.gripper_samples = []
        self.tcp = None
        self.attach_state = None
        self.have_joint_states = False
        self.create_subscription(PointStamped, self.param("cube_topic"), self.on_cube, 10)
        self.create_subscription(PointStamped, self.param("gripper_topic"), self.on_gripper, 10)
        self.create_subscription(PoseStamped, self.param("tcp_topic"), self.on_tcp, 10)
        self.create_subscription(String, self.param("attach_state_topic"), self.on_attach_state, 10)
        self.joint_sub = self.create_subscription(JointState, "/joint_states",
                                                  self.on_joint_states, 10)

        yaw = float(self.param("robot_yaw"))
        self.world_to_base_rot = np.array(
            [[math.cos(yaw), math.sin(yaw), 0.0], [-math.sin(yaw), math.cos(yaw), 0.0], [0, 0, 1.0]]
        )
        self.robot_origin = np.array([self.param("robot_x"), self.param("robot_y"), 0.0])

    # ------------------------------------------------------------------ helpers
    def param(self, name):
        return self.get_parameter(name).value

    def on_cube(self, msg):
        with self.lock:
            self.cube_samples.append((self.seconds(msg.header.stamp), self.to_base(msg.point)))
            self.cube_samples = self.cube_samples[-200:]

    def on_gripper(self, msg):
        with self.lock:
            self.gripper_samples.append((self.seconds(msg.header.stamp), self.to_base(msg.point)))
            self.gripper_samples = self.gripper_samples[-200:]

    @staticmethod
    def seconds(stamp):
        return stamp.sec + stamp.nanosec * 1e-9

    def on_tcp(self, msg):
        with self.lock:
            self.tcp = np.array([msg.pose.position.x, msg.pose.position.y, msg.pose.position.z])

    def on_attach_state(self, msg):
        self.attach_state = msg.data
        self.get_logger().info(f"Detachable joint: {msg.data}")

    def on_joint_states(self, _msg):
        self.have_joint_states = True  # that is all: hundreds of messages a second are dear
        if self.joint_sub is not None:
            self.destroy_subscription(self.joint_sub)
            self.joint_sub = None

    def to_base(self, point):
        world = np.array([point.x, point.y, point.z])
        return self.world_to_base_rot @ (world - self.robot_origin)

    def averaged(self, samples_attr, window, timeout):
        """Median of the images taken from now on, over `window` simulated seconds. Waits for
        them up to `timeout` simulated seconds: a slow PC only makes it wait longer."""
        begin = self.sim_now()
        with self.lock:
            setattr(self, samples_attr, [])
        while rclpy.ok() and self.sim_now() - begin < timeout:
            time.sleep(0.02)
            with self.lock:
                samples = [s for s in getattr(self, samples_attr) if s[0] >= begin]
            if len(samples) >= int(self.param("vision_samples")) \
                    and samples[-1][0] - samples[0][0] >= window:
                return np.median(np.array([s[1] for s in samples]), axis=0)
        return None

    def sim_now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def wait_future(self, future, timeout):
        start = time.monotonic()
        while not future.done():
            if time.monotonic() - start > timeout:
                return None
            time.sleep(0.02)
        return future.result()

    def move(self, position, yaw, duration=0.0, label=""):
        goal = MoveToPose.Goal()
        goal.target.header.frame_id = self.param("base_frame")
        goal.target.pose.position.x = float(position[0])
        goal.target.pose.position.y = float(position[1])
        goal.target.pose.position.z = float(position[2])
        qx, qy, qz, qw = quaternion_down(yaw)
        goal.target.pose.orientation.x = qx
        goal.target.pose.orientation.y = qy
        goal.target.pose.orientation.z = qz
        goal.target.pose.orientation.w = qw
        goal.duration = float(duration)
        self.get_logger().info(
            f"[{label}] moving TCP to ({position[0]:.3f}, {position[1]:.3f}, {position[2]:.3f})"
        )
        handle = self.wait_future(self.move_client.send_goal_async(goal), 10.0)
        if handle is None or not handle.accepted:
            self.get_logger().error(f"[{label}] goal rejected")
            return False
        response = self.wait_future(handle.get_result_async(), 120.0)
        if response is None:
            self.get_logger().error(f"[{label}] no result")
            return False
        result = response.result
        self.get_logger().info(
            f"[{label}] {result.message}: position error {result.position_error * 1000:.1f} mm, "
            f"orientation error {math.degrees(result.orientation_error):.2f} deg"
        )
        # A small tolerance miss is not fatal (e.g. contact while closing on the cube).
        return result.success or (result.message == "tolerance not met" and result.position_error < 0.03)

    def gripper(self, position, label):
        goal = GripperCommand.Goal()
        goal.command.position = float(position)
        goal.command.max_effort = float(self.param("gripper_max_effort"))
        self.get_logger().info(f"[{label}] gripper to {position:.2f} rad")
        handle = self.wait_future(self.gripper_client.send_goal_async(goal), 10.0)
        if handle is None or not handle.accepted:
            self.get_logger().error(f"[{label}] gripper goal rejected")
            return False
        response = self.wait_future(handle.get_result_async(), 15.0)
        if response is None:
            self.get_logger().warning(f"[{label}] gripper timed out, continuing")
            return True
        r = response.result
        self.get_logger().info(
            f"[{label}] gripper at {r.position:.3f} rad (stalled={r.stalled}, reached={r.reached_goal})"
        )
        return True

    # ----------------------------------------------------------------- sequence
    def release_startup_attachment(self):
        """Fortress < 6.18 welds the cube at startup: detach it once before moving."""
        if not self.param("use_detachable_joint"):
            return
        start = time.monotonic()
        while self.attach_state is None and time.monotonic() - start < 1.0:
            time.sleep(0.1)
        if self.attach_state == "attached":
            self.get_logger().info("Releasing the startup attachment of the cube")
            self.detach_pub.publish(Empty())
            start = time.monotonic()
            while self.attach_state != "detached" and time.monotonic() - start < 5.0:
                time.sleep(0.1)
        else:
            # No state message: either already detached or a release with initial_attach.
            self.detach_pub.publish(Empty())

    def prepare(self):
        """Everything that does not need the cube: servers up, arm at home, gripper open."""
        self.get_logger().info("Waiting for joint states, planner and gripper action servers")
        while rclpy.ok() and not self.have_joint_states:
            time.sleep(0.2)
        if not self.move_client.wait_for_server(timeout_sec=60.0):
            self.get_logger().error("move_to_pose action server not available")
            return False
        if not self.gripper_client.wait_for_server(timeout_sec=60.0):
            self.get_logger().error("gripper action server not available")
            return False
        time.sleep(float(self.param("start_delay")))
        self.release_startup_attachment()

        yaw = float(self.param("grasp_yaw")) - float(self.param("robot_yaw"))
        home = np.array(self.param("home_position"), dtype=float)
        return (self.move(home, yaw, label="home")
                and self.gripper(self.param("gripper_open"), "open"))

    def run(self):
        return self.prepare() and self.pick()

    def pick(self):
        yaw = float(self.param("grasp_yaw")) - float(self.param("robot_yaw"))
        cube = self.averaged("cube_samples", self.param("vision_window"), self.param("vision_timeout"))
        if cube is None:
            self.get_logger().error("No cube detection from the camera")
            return False
        self.get_logger().info(f"Cube (vision, base frame): {np.round(cube, 4).tolist()}")

        pregrasp = cube + np.array([0.0, 0.0, self.param("pregrasp_height")])
        if not self.move(pregrasp, yaw, label="pre-grasp"):
            return False

        target_xy = cube[:2].copy()
        if self.param("visual_correction"):
            target_xy = self.visual_correction(cube, target_xy)

        grasp = np.array([target_xy[0], target_xy[1], cube[2] + self.param("grasp_height_offset")])
        above = np.array([grasp[0], grasp[1], pregrasp[2]])
        if np.linalg.norm(above - pregrasp) > 1e-3 and not self.move(above, yaw, label="align"):
            return False
        if not self.move(grasp, yaw, self.param("approach_duration"), label="descend"):
            return False

        self.gripper(self.param("gripper_closed"), "close")
        if self.param("use_detachable_joint"):
            self.get_logger().info("Attaching the cube (detachable joint)")
            self.attach_pub.publish(Empty())
            time.sleep(0.2)

        lift = grasp + np.array([0.0, 0.0, self.param("lift_height")])
        if not self.move(lift, yaw, self.param("approach_duration"), label="lift"):
            return False
        return self.check_success(cube)

    def visual_correction(self, cube, target_xy):
        gripper_vis = self.averaged("gripper_samples", self.param("vision_window"), 5.0)
        with self.lock:
            tcp = None if self.tcp is None else self.tcp.copy()
        if gripper_vis is None or tcp is None:
            self.get_logger().warning("No gripper detection: skipping the visual correction")
            return target_xy
        bias = tcp[:2] - gripper_vis[:2]  # kinematic minus visual gripper position
        self.get_logger().info(
            f"Gripper vision {np.round(gripper_vis, 4).tolist()} vs kinematics "
            f"{np.round(tcp, 4).tolist()}: xy bias {np.linalg.norm(bias) * 1000:.1f} mm"
        )
        if np.linalg.norm(bias) > float(self.param("max_visual_correction")):
            self.get_logger().warning("Visual bias above max_visual_correction: not applied")
            return target_xy
        # Image-space error cube - gripper, mapped onto the kinematic TCP.
        return tcp[:2] + (cube[:2] - gripper_vis[:2])

    def check_success(self, cube_before):
        cube_after = self.averaged("cube_samples", 0.3, 20.0)
        with self.lock:
            tcp = None if self.tcp is None else self.tcp.copy()
        if cube_after is None or tcp is None:
            self.get_logger().error("PICK RESULT: unknown (cube not visible after the lift)")
            return False
        raised = cube_after[2] - cube_before[2]
        distance = np.linalg.norm(cube_after - tcp)
        ok = raised > 0.5 * self.param("lift_height") and distance < self.param("success_radius")
        self.get_logger().info(
            f"PICK RESULT: {'SUCCESS' if ok else 'FAILURE'} (cube raised {raised * 1000:.0f} mm, "
            f"{distance * 1000:.0f} mm from the TCP)"
        )
        return ok


def main(args=None):
    rclpy.init(args=args)
    node = PickCube()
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
