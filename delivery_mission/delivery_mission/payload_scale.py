"""The drone's scale: how much lies on the tray, from the load cell under it.

  in   /quadcopter/payload/force   geometry_msgs/WrenchStamped, load cell between tray and body
       /quadcopter/imu             the accelerometer
       /quadcopter/mission_state   "landed": the tray is still empty, set the zero again
  out  /quadcopter/payload/mass    std_msgs/Float64, kg, 10 Hz

The cell feels mass x (gravity + acceleration), and the accelerometer measures just that
gravity + acceleration: their ratio is the mass, on the ground and in flight. Both go through
the same low-pass filter. The zero of a load cell is unknown and the tray weighs too, so the
reading with the empty tray is subtracted (tare).
"""

import math

import rclpy
from geometry_msgs.msg import WrenchStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import Imu
from std_msgs.msg import Float64, String


class Scale:
    def __init__(self, time_constant=0.3, tare_time=1.0):
        self.time_constant, self.tare_time = time_constant, tare_time
        self.force = self.acc = None  # filtered
        self.zero = None
        self.samples, self.tare_from = [], None

    def low_pass(self, old, new, dt):
        return new if old is None else old + (1 - math.exp(-dt / self.time_constant)) * (new - old)

    def on_acc(self, az, dt):
        self.acc = self.low_pass(self.acc, az, dt)

    def tare(self, t):
        """Zero = mean of the next tare_time seconds."""
        self.samples, self.tare_from = [], t

    def on_force(self, fz, t, dt):
        """Returns the mass in kg, or None while there is no zero."""
        self.force = self.low_pass(self.force, fz, dt)
        if self.acc is None or self.acc < 3.0:  # nearly free fall: nothing to weigh with
            return None
        total = self.force / self.acc
        if self.tare_from is not None and t - self.tare_from > 3 * self.time_constant:
            self.samples.append(total)
            if t - self.tare_from > 3 * self.time_constant + self.tare_time:
                self.zero, self.tare_from = sum(self.samples) / len(self.samples), None
        return None if self.zero is None else total - self.zero


class PayloadScale(Node):
    def __init__(self):
        super().__init__("payload_scale")
        ns = self.declare_parameter("namespace", "/quadcopter").value
        self.scale = Scale()
        self.t_force = self.t_acc = None
        self.published = -math.inf
        self.pub = self.create_publisher(Float64, f"{ns}/payload/mass", 10)
        self.create_subscription(Imu, f"{ns}/imu", self.on_imu, qos_profile_sensor_data)
        self.create_subscription(WrenchStamped, f"{ns}/payload/force", self.on_force, 20)
        self.create_subscription(String, f"{ns}/mission_state", self.on_state,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_imu(self, msg):
        t = msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec
        if self.t_acc is not None and t > self.t_acc:
            self.scale.on_acc(msg.linear_acceleration.z, t - self.t_acc)
        self.t_acc = t

    def on_state(self, msg):
        if msg.data == "landed" and self.t_force is not None:
            self.get_logger().info("Landed, the tray is empty: setting the zero of the scale")
            self.scale.tare(self.t_force)

    def on_force(self, msg):
        t = msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec or self.now()
        if self.t_force is None:
            self.scale.tare(t)
        elif t > self.t_force:
            mass = self.scale.on_force(msg.wrench.force.z, t, t - self.t_force)
            if mass is not None and t - self.published > 0.095:
                self.published = t
                self.pub.publish(Float64(data=mass))
        self.t_force = t


def main(args=None):
    rclpy.init(args=args)
    try:
        rclpy.spin(PayloadScale())
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
