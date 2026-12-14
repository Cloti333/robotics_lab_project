"""Small helpers shared by the drone navigation nodes (no ROS imports at module level
except message types, so the numeric parts can be tested without a ROS install)."""

import math
import os

import numpy as np
import yaml


def quat_to_matrix(x, y, z, w):
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def yaw_of_quat(x, y, z, w):
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def transform_to_rt(transform):
    """geometry_msgs/Transform -> (3x3 rotation, translation)."""
    q = transform.rotation
    t = transform.translation
    return quat_to_matrix(q.x, q.y, q.z, q.w), np.array([t.x, t.y, t.z])


_FLOAT32 = 7  # sensor_msgs/PointField.FLOAT32


def cloud_xyz(msg):
    """PointCloud2 -> N x 3 float array of the finite x, y, z (any point layout)."""
    offsets = {}
    for field in msg.fields:
        if field.name in ("x", "y", "z") and field.datatype == _FLOAT32:
            offsets[field.name] = field.offset
    if len(offsets) != 3 or msg.point_step == 0:
        return np.zeros((0, 3))
    count = msg.width * msg.height
    raw = np.frombuffer(bytes(msg.data), dtype=np.uint8)[: count * msg.point_step]
    raw = raw.reshape(count, msg.point_step)
    dtype = np.dtype(">f4" if msg.is_bigendian else "<f4")
    cols = [raw[:, offsets[k]:offsets[k] + 4].copy().view(dtype).ravel() for k in ("x", "y", "z")]
    points = np.stack(cols, axis=1).astype(float)
    return points[np.all(np.isfinite(points), axis=1)]


def saved_layer_heights(map_dir):
    """Flight-layer heights of the maps saved in map_dir, or None."""
    try:
        with np.load(os.path.join(os.path.expanduser(map_dir), "layers.npz")) as data:
            return [round(float(z), 3) for z in data["heights"]]
    except (OSError, KeyError, ValueError):
        return None


def path_length(points):
    """Length of a polyline (N x 2)."""
    points = np.asarray(points, dtype=float)
    return float(np.sum(np.linalg.norm(np.diff(points, axis=0), axis=1))) if len(points) > 1 else 0.0


class GridSpec:
    """Fixed 2D grid in the map frame: origin (x, y) of cell (0, 0)'s corner."""

    def __init__(self, origin_x, origin_y, width_m, height_m, resolution):
        self.origin = np.array([origin_x, origin_y], dtype=float)
        self.resolution = float(resolution)
        self.width = int(round(width_m / resolution))
        self.height = int(round(height_m / resolution))

    @property
    def shape(self):
        return (self.height, self.width)  # rows = y, cols = x

    def to_cell(self, xy):
        """N x 2 world -> N x 2 int (col, row); no bounds check."""
        return np.floor((np.asarray(xy, dtype=float) - self.origin) / self.resolution).astype(int)

    def inside(self, cells):
        return ((cells[..., 0] >= 0) & (cells[..., 0] < self.width)
                & (cells[..., 1] >= 0) & (cells[..., 1] < self.height))

    def to_world(self, col, row):
        return self.origin + (np.array([col, row], dtype=float) + 0.5) * self.resolution


def disk_kernel(radius_cells):
    r = max(0, int(math.ceil(radius_cells)))
    yy, xx = np.mgrid[-r:r + 1, -r:r + 1]
    return (xx * xx + yy * yy <= radius_cells * radius_cells + 1e-9).astype(np.uint8)


def write_pgm_map(path_no_ext, occupancy, spec, frame_comment="map"):
    """Write an occupancy grid (int8: -1 unknown, 0..100) as map_server pgm + yaml."""
    height, width = occupancy.shape
    image = np.full((height, width), 205, dtype=np.uint8)  # unknown
    image[(occupancy >= 0) & (occupancy < 25)] = 254
    image[occupancy >= 65] = 0
    image = np.flipud(image)  # pgm row 0 is the top (max y)
    with open(path_no_ext + ".pgm", "wb") as f:
        f.write(f"P5\n# {frame_comment}\n{width} {height}\n255\n".encode())
        f.write(image.tobytes())
    meta = {
        "image": os.path.basename(path_no_ext) + ".pgm",
        "mode": "trinary",
        "resolution": float(spec.resolution),
        "origin": [float(spec.origin[0]), float(spec.origin[1]), 0.0],
        "negate": 0,
        "occupied_thresh": 0.65,
        "free_thresh": 0.196,  # 205 (unknown) -> 0.196, not below it -> unknown
    }
    with open(path_no_ext + ".yaml", "w") as f:
        yaml.safe_dump(meta, f, default_flow_style=None)


def lookup_near(buffer, target, source, stamp, max_lag):
    """Transform target <- source at `stamp`; if TF has not caught up yet (or is slightly
    behind, as with sim time under load), fall back to the latest transform when it is at
    most `max_lag` seconds away from the requested stamp. Never blocks.

    Returns the TransformStamped, or raises tf2_ros.TransformException."""
    from rclpy.time import Time
    from tf2_ros import TransformException
    try:
        return buffer.lookup_transform(target, source, stamp)
    except TransformException as exc:
        latest = buffer.lookup_transform(target, source, Time())
        s = latest.header.stamp
        lag = abs(stamp.nanoseconds - (s.sec * 1_000_000_000 + s.nanosec)) / 1e9
        if lag > max_lag:
            raise TransformException(f"{exc} (latest is {lag:.2f} s away)")
        return latest


class LidarGate:
    """Subscription to the lidar cloud that the mission can switch off and on again.

    Topic enable_topic (std_msgs/Bool, latched). Paused: no subscription, so no node handles
    the clouds, and sensor_throttle slows the lidar down in Gazebo. on_change(enabled) is called after it."""

    def __init__(self, node, callback, on_change=None):
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        from std_msgs.msg import Bool
        self.node, self.callback, self.on_change = node, callback, None
        self.topic = node.get_parameter("cloud_topic").value
        self.enabled, self.subscription = False, None
        self.set(True)
        self.on_change = on_change
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        node.declare_parameter("lidar_enable_topic", "/quadcopter/lidar/enable")
        node.create_subscription(Bool, node.get_parameter("lidar_enable_topic").value,
                                 lambda m: self.set(m.data), latched)

    def set(self, enabled):
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import PointCloud2
        if enabled == self.enabled:
            return
        self.enabled = enabled
        if enabled:
            self.subscription = self.node.create_subscription(
                PointCloud2, self.topic, self.callback, qos_profile_sensor_data)
        else:
            self.node.destroy_subscription(self.subscription)
            self.subscription = None
        if self.on_change is not None:
            self.on_change(enabled)
