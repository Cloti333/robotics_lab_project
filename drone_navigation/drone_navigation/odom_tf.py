"""TF from the quadcopter odometry, split for 2D navigation:

  <ns>/odom -> <ns>/base_footprint   x, y, yaw   (z = 0: the plane Nav2 and SLAM work in)
  <ns>/base_footprint -> <ns>/base_link   z, roll, pitch

robot_state_publisher continues the tree from base_link (camera, lidar, tray, rotors).
"""

import math

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from tf2_ros import TransformBroadcaster

from drone_navigation.common import quat_to_matrix, yaw_of_quat


def quat_from_rpy(roll, pitch, yaw):
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy)


class OdomTf(Node):
    def __init__(self, subscribe=True):
        super().__init__("odom_tf")
        self.declare_parameter("odom_topic", "/quadcopter/odom")
        self.declare_parameter("odom_frame", "quadcopter/odom")
        self.declare_parameter("footprint_frame", "quadcopter/base_footprint")
        self.declare_parameter("base_frame", "quadcopter/base_link")
        self.odom_frame = self.get_parameter("odom_frame").value
        self.footprint = self.get_parameter("footprint_frame").value
        self.base = self.get_parameter("base_frame").value
        self.broadcaster = TransformBroadcaster(self)
        if subscribe:
            self.create_subscription(
                Odometry, self.get_parameter("odom_topic").value, self.on_odom, 20)

    def on_odom(self, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = yaw_of_quat(q.x, q.y, q.z, q.w)
        rot = quat_to_matrix(q.x, q.y, q.z, q.w)
        # roll/pitch of base_link relative to the yaw-only footprint frame
        cy, sy = math.cos(yaw), math.sin(yaw)
        local = [[cy, sy, 0.0], [-sy, cy, 0.0], [0.0, 0.0, 1.0]]
        r = [[sum(local[i][k] * rot[k][j] for k in range(3)) for j in range(3)] for i in range(3)]
        pitch = math.asin(max(-1.0, min(1.0, -r[2][0])))
        roll = math.atan2(r[2][1], r[2][2])

        stamp = msg.header.stamp
        a = TransformStamped()
        a.header.stamp = stamp
        a.header.frame_id = self.odom_frame
        a.child_frame_id = self.footprint
        a.transform.translation.x = p.x
        a.transform.translation.y = p.y
        a.transform.rotation.z = math.sin(yaw / 2)
        a.transform.rotation.w = math.cos(yaw / 2)

        b = TransformStamped()
        b.header.stamp = stamp
        b.header.frame_id = self.footprint
        b.child_frame_id = self.base
        b.transform.translation.z = p.z
        qx, qy, qz, qw = quat_from_rpy(roll, pitch, 0.0)
        b.transform.rotation.x, b.transform.rotation.y = qx, qy
        b.transform.rotation.z, b.transform.rotation.w = qz, qw
        self.broadcaster.sendTransform([a, b])


def main(args=None):
    rclpy.init(args=args)
    node = OdomTf()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
