"""Camera subscriptions of the detectors: reliable, and only while the arm needs them."""

from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool

IMAGE_QOS = QoSProfile(depth=3, reliability=ReliabilityPolicy.RELIABLE)


class CameraGate:
    """RGB and depth subscriptions, reliable: an image is many packets, and with best effort one
    lost packet loses the image, so on a busy PC few RGB frames had a depth frame.

    With enable_topic (std_msgs/Bool, latched) the camera is off until someone needs it: the
    subscriptions are dropped (and sensor_throttle slows the camera down). start() creates the subscriptions and returns them."""

    def __init__(self, node, start, on_change=None):
        node.declare_parameter("enable_topic", "")
        self.node, self.start, self.on_change = node, start, on_change
        self.subscriptions = None
        topic = node.get_parameter("enable_topic").value
        if topic:
            latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                 reliability=ReliabilityPolicy.RELIABLE)
            node.create_subscription(Bool, topic, lambda m: self.set(m.data), latched)
        else:
            self.set(True)

    def set(self, enabled):
        if enabled == (self.subscriptions is not None):
            return
        if enabled:
            self.subscriptions = self.start()
        else:
            for subscription in self.subscriptions:
                self.node.destroy_subscription(subscription)
            self.subscriptions = None
        if self.on_change is not None:
            self.on_change(enabled)

