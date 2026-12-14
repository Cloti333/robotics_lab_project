"""Layered 2D maps and a 3D voxel map from the drone's lidar, in the map frame.

Every point cloud is moved to the map frame (TF from slam_toolbox in the exploration
mission, from AMCL on the saved map) and:

  * layers: one 2D grid per flight height z_i. A cell is occupied when at least
    min_hits points fell in it with z within z_i +- band_half. (Hits only: the depot
    is static; Nav2's own obstacle layers handle what moves.)
  * voxels: 3D occupancy at voxel_size, for RViz and the report (the "3D map").

Published (transient local, re-sent when they change):
  /drone_map/layer_<i>     nav_msgs/OccupancyGrid   one per layer (0 free, 100 occupied)
  /drone_map/voxels        sensor_msgs/PointCloud2  voxel centres
  /nav_map                 nav_msgs/OccupancyGrid   the active layer, read by the Nav2
                                                    global costmap (static layer)
The active layer is chosen with /quadcopter/active_layer (std_msgs/Float64, a height).

Services:
  ~/save  (std_srvs/Trigger)  writes map_dir/: layers.npz, layer_<i>.pgm/.yaml,
          slam_map.pgm/.yaml (last /map from slam_toolbox, for map_server + AMCL in the
          next mission) and voxels.pcd
On start-up, if load:=true, layers.npz and voxels are read back from map_dir.
"""

import math
import os

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Float64
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener

from drone_navigation.common import GridSpec, LidarGate, cloud_xyz, lookup_near, transform_to_rt, write_pgm_map
from drone_navigation.layer_planner import fill_layers


def latched_qos():
    return QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                      reliability=ReliabilityPolicy.RELIABLE)


class LayerMapper(Node):
    def __init__(self):
        super().__init__("layer_mapper")
        p = self.declare_parameter
        p("cloud_topic", "/quadcopter/lidar/points")
        p("cloud_frame", "quadcopter/lidar_link")
        p("map_frame", "map")
        p("slam_map_topic", "/map")
        p("nav_map_topic", "/nav_map")
        p("active_layer_topic", "/quadcopter/active_layer")
        p("layer_heights", [0.9, 1.4, 1.9, 2.4, 2.9])  # world z of the flight layers
        p("band_half", 0.5)
        p("initial_layer_z", 0.9)
        # Fixed map extent (map frame): the depot is x -6..24, y -6.5..7.3
        p("origin_x", -8.0)
        p("origin_y", -8.0)
        p("width", 34.0)
        p("height", 17.0)
        p("resolution", 0.1)
        p("min_hits", 3)
        p("self_radius", 0.45)
        p("range_max", 20.0)
        p("voxel_size", 0.1)
        p("voxel_min_z", -0.75)  # skip the floor
        p("voxel_max_z", 6.0)
        # Free space: lidar rays crossed the middle (+-0.3 m, three 0.2 m slices) of the
        # layer in that cell. Needed to fly below an overhang (see layer_planner.fill_layers).
        p("record_free", True)
        # A cell is an obstacle only if hits >= hit_ratio * rays that went through it: stray
        # points add up over a long flight and would close real gaps.
        p("hit_ratio", 0.03)
        p("free_range", 10.0)  # m, rays are followed up to here
        p("publish_period", 2.0)
        p("fill_down", True)  # /nav_map: higher-layer obstacles also block lower layers
        p("max_tf_lag", 0.3)  # s; use the latest TF if the exact stamp is not there
        p("map_dir", os.path.expanduser("~/ros2_ws/src/drone_maps"))
        p("load", False)
        # False: fly on the loaded map as it is. The depot does not change, and adding the
        # clouds of a later flight, localized a few cm off, only thickens the walls.
        p("update", True)
        self.param = lambda n: self.get_parameter(n).value  # noqa: E731

        self.spec = GridSpec(self.param("origin_x"), self.param("origin_y"),
                             self.param("width"), self.param("height"), self.param("resolution"))
        self.heights = [float(z) for z in self.param("layer_heights")]
        self.hits = [np.zeros(self.spec.shape, dtype=np.uint16) for _ in self.heights]
        # per layer, one bit per height slice crossed by a ray (7 = all three seen free)
        self.free_bits = [np.zeros(self.spec.shape, dtype=np.uint8) for _ in self.heights]
        self.passes = [np.zeros(self.spec.shape, dtype=np.uint16) for _ in self.heights]
        self.voxels = set()
        self.active = self.layer_index(float(self.param("initial_layer_z")))
        self.slam_map = None
        self.dirty = True
        self.voxels_dirty = True
        self.last_nav_sent = None

        self.loaded = False
        if self.param("load"):
            self.load()

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self, spin_thread=True)
        self.layer_pubs = [self.create_publisher(OccupancyGrid, f"/drone_map/layer_{i}", latched_qos())
                           for i in range(len(self.heights))]
        self.nav_pub = self.create_publisher(OccupancyGrid, self.param("nav_map_topic"), latched_qos())
        self.voxel_pub = self.create_publisher(PointCloud2, "/drone_map/voxels", latched_qos())
        if self.param("update") or not self.loaded:
            self.gate = LidarGate(self, self.on_cloud)
        self.create_subscription(Float64, self.param("active_layer_topic"), self.on_layer, 10)
        self.create_subscription(OccupancyGrid, self.param("slam_map_topic"), self.on_slam_map,
                                 latched_qos())
        self.create_service(Trigger, "~/save", self.on_save)
        self.create_timer(float(self.param("publish_period")), self.publish_maps)
        self.warned = False
        self.clouds_used = 0
        self.clouds_dropped = 0
        self.create_timer(10.0, self.report)
        self.get_logger().info(
            "Layers at z = " + ", ".join(f"{z:.1f}" for z in self.heights)
            + f" (+-{self.param('band_half')} m); maps in {self.param('map_dir')}")

    # ------------------------------------------------------------------ input
    def layer_index(self, z):
        return int(np.argmin([abs(z - h) for h in self.heights]))

    def report(self):
        if self.clouds_dropped and not self.clouds_used:
            self.get_logger().warning(f"No point cloud used yet ({self.clouds_dropped} without TF: "
                                      f"{getattr(self, 'last_tf_error', '')})")
        self.clouds_used = self.clouds_dropped = 0

    def on_layer(self, msg):
        index = self.layer_index(msg.data)
        if index != self.active:
            self.active = index
            self.get_logger().info(f"Active layer {index} (z = {self.heights[index]:.1f} m)")
            self.publish_maps(force_nav=True)

    def on_slam_map(self, msg):
        self.slam_map = msg

    def on_cloud(self, msg):
        frame = self.param("cloud_frame") or msg.header.frame_id
        try:
            tf = lookup_near(self.tf_buffer, self.param("map_frame"), frame,
                             Time.from_msg(msg.header.stamp), float(self.param("max_tf_lag")))
        except TransformException as exc:
            self.clouds_dropped += 1
            self.last_tf_error = str(exc)
            if not self.warned:
                self.get_logger().warning(f"Waiting for TF map <- lidar ({exc})")
                self.warned = True
            return
        self.clouds_used += 1
        rot, trans = transform_to_rt(tf.transform)
        local = cloud_xyz(msg)
        dist = np.linalg.norm(local, axis=1)
        local = local[(dist > float(self.param("self_radius")))
                      & (dist < float(self.param("range_max")) - 0.05)]  # drop max-range returns
        if len(local) == 0:
            return
        points = local @ rot.T + trans
        self.integrate(points)
        if self.param("record_free"):
            self.integrate_free(trans, points)

    def integrate(self, points):
        cells = self.spec.to_cell(points[:, :2])
        inside = self.spec.inside(cells)
        half = float(self.param("band_half"))
        for i, z in enumerate(self.heights):
            sel = inside & (np.abs(points[:, 2] - z) <= half)
            if np.any(sel):
                c = cells[sel]
                np.add.at(self.hits[i], (c[:, 1], c[:, 0]), 1)
                np.minimum(self.hits[i], 60000, out=self.hits[i])
                self.dirty = True
        size = float(self.param("voxel_size"))
        zsel = (points[:, 2] >= float(self.param("voxel_min_z"))) & \
               (points[:, 2] <= float(self.param("voxel_max_z")))
        if np.any(zsel):
            keys = np.floor(points[zsel] / size).astype(np.int64)
            packed = ((keys[:, 0] + 100000) * 200000 + (keys[:, 1] + 100000)) * 200000 \
                + (keys[:, 2] + 100000)
            before = len(self.voxels)
            self.voxels.update(np.unique(packed).tolist())
            if len(self.voxels) != before:
                self.voxels_dirty = True

    def integrate_free(self, origin, points, step=0.1, margin=0.2):
        """Mark the cells crossed by the rays origin -> points (every third ray)."""
        rays = points[::3] - origin
        length = np.linalg.norm(rays, axis=1)
        reach = np.minimum(length - margin, float(self.param("free_range")))
        s = np.arange(0.5, float(self.param("free_range")), step)
        ray, k = np.nonzero(s[None, :] < reach[:, None])
        if len(ray) == 0:
            return
        samples = origin + rays[ray] * (s[k] / length[ray])[:, None]
        cells = self.spec.to_cell(samples[:, :2])
        inside = self.spec.inside(cells)
        for i, z in enumerate(self.heights):
            slices = np.floor((samples[:, 2] - (z - 0.3)) / 0.2).astype(int)
            for b in range(3):
                c = cells[inside & (slices == b)]
                self.free_bits[i][c[:, 1], c[:, 0]] |= 1 << b
            c = cells[inside & (slices >= 0) & (slices < 3)]
            count = np.bincount(c[:, 1] * self.spec.width + c[:, 0],
                                minlength=self.spec.width * self.spec.height)
            total = self.passes[i] + count.reshape(self.spec.shape)
            self.passes[i] = np.minimum(total, 60000).astype(np.uint16)

    # ----------------------------------------------------------------- output
    def seen_free(self, i):
        return (self.free_bits[i] == 7) & ~self.occupied(i)

    def occupied(self, i):
        return ((self.hits[i] >= int(self.param("min_hits")))
                & (self.hits[i] >= float(self.param("hit_ratio")) * self.passes[i]))

    def nav_occupied(self, i):
        """What Nav2 gets for layer i: with fill_down, obstacles of the layers above too,
        except where the lidar saw free space in this layer (layer_planner.fill_layers)."""
        if not self.param("fill_down"):
            return self.occupied(i)
        n = len(self.heights)
        return fill_layers([self.occupied(j) for j in range(n)],
                           [self.seen_free(j) for j in range(n)])[i]

    def grid_msg(self, i, nav=False):
        msg = OccupancyGrid()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.param("map_frame")
        msg.info.resolution = self.spec.resolution
        msg.info.width = self.spec.width
        msg.info.height = self.spec.height
        msg.info.origin.position.x = float(self.spec.origin[0])
        msg.info.origin.position.y = float(self.spec.origin[1])
        msg.info.origin.orientation.w = 1.0
        if nav:
            data = np.where(self.nav_occupied(i), 100, 0)
        else:  # 100 obstacle, 0 seen free by the lidar, -1 never observed
            data = np.where(self.occupied(i), 100, np.where(self.seen_free(i), 0, -1))
        msg.data = data.astype(np.int8).ravel().tolist()
        return msg

    def publish_maps(self, force_nav=False):
        if self.dirty:
            for i, pub in enumerate(self.layer_pubs):
                pub.publish(self.grid_msg(i))
        # The Nav2 static layer rebuilds the whole costmap on every message: send the
        # active layer when it changes, and at most every 10 s while it is updated.
        now = self.get_clock().now().nanoseconds * 1e-9
        if force_nav or self.last_nav_sent is None or (self.dirty and now - self.last_nav_sent > 10.0):
            self.nav_pub.publish(self.grid_msg(self.active, nav=True))
            self.last_nav_sent = now
        self.dirty = False
        if self.voxels_dirty:
            self.voxel_pub.publish(self.voxel_msg())
            self.voxels_dirty = False

    def voxel_centres(self):
        if not self.voxels:
            return np.zeros((0, 3))
        packed = np.fromiter(self.voxels, dtype=np.int64, count=len(self.voxels))
        kz = packed % 200000 - 100000
        rest = packed // 200000
        ky = rest % 200000 - 100000
        kx = rest // 200000 - 100000
        return (np.stack([kx, ky, kz], axis=1) + 0.5) * float(self.param("voxel_size"))

    def voxel_msg(self):
        centres = self.voxel_centres().astype(np.float32)
        msg = PointCloud2()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.param("map_frame")
        msg.height = 1
        msg.width = len(centres)
        msg.fields = [PointField(name=n, offset=4 * k, datatype=PointField.FLOAT32, count=1)
                      for k, n in enumerate("xyz")]
        msg.is_bigendian = False
        msg.point_step = 12
        msg.row_step = 12 * len(centres)
        msg.is_dense = True
        msg.data = centres.tobytes()
        return msg

    # ------------------------------------------------------------ save / load
    def on_save(self, request, response):
        try:
            response.message = self.save()
            response.success = True
        except OSError as exc:
            response.success = False
            response.message = str(exc)
        self.get_logger().info(response.message)
        return response

    def save(self):
        folder = os.path.expanduser(self.param("map_dir"))
        os.makedirs(folder, exist_ok=True)
        np.savez_compressed(
            os.path.join(folder, "layers.npz"), hits=np.stack(self.hits), free=np.stack(self.free_bits),
            passes=np.stack(self.passes),
            heights=np.array(self.heights), origin=self.spec.origin,
            resolution=self.spec.resolution, voxels=self.voxel_centres())
        for i in range(len(self.heights)):
            occ = np.where(self.occupied(i), 100, 0).astype(np.int8)
            write_pgm_map(os.path.join(folder, f"layer_{i}"), occ, self.spec,
                          f"flight layer {i}, z = {self.heights[i]:.2f} m")
        saved = ["layers.npz", "layer_*.pgm/yaml"]
        if self.slam_map is not None:
            info = self.slam_map.info
            spec = GridSpec(info.origin.position.x, info.origin.position.y,
                            info.width * info.resolution, info.height * info.resolution,
                            info.resolution)
            spec.width, spec.height = info.width, info.height
            occ = np.array(self.slam_map.data, dtype=np.int8).reshape(info.height, info.width)
            write_pgm_map(os.path.join(folder, "slam_map"), occ, spec, "slam_toolbox map")
            saved.append("slam_map.pgm/yaml")
        self.write_pcd(os.path.join(folder, "voxels.pcd"))
        saved.append("voxels.pcd")
        return f"Saved {', '.join(saved)} in {folder}"

    def write_pcd(self, path):
        pts = self.voxel_centres()
        with open(path, "w") as f:
            f.write("# .PCD v0.7\nVERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n"
                    f"WIDTH {len(pts)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {len(pts)}\n"
                    "DATA ascii\n")
            for x, y, z in pts:
                f.write(f"{x:.3f} {y:.3f} {z:.3f}\n")

    def load(self):
        path = os.path.join(os.path.expanduser(self.param("map_dir")), "layers.npz")
        if not os.path.exists(path):
            self.get_logger().warning(f"No saved layers in {path}: starting empty")
            return
        data = np.load(path)
        hits = data["hits"]
        same = (hits.shape[1:] == self.spec.shape and len(hits) == len(self.heights)
                and np.allclose(data["origin"], self.spec.origin)
                and math.isclose(float(data["resolution"]), self.spec.resolution))
        if not same:
            self.get_logger().error("Saved layers have a different grid or layer count: ignored")
            return
        self.hits = [h.astype(np.uint16) for h in hits]
        if "free" in data:
            self.free_bits = [f.astype(np.uint8) for f in data["free"]]
            if "passes" in data:
                self.passes = [c.astype(np.uint16) for c in data["passes"]]
        else:
            self.get_logger().warning("The saved map has no free-space data: gaps below "
                                      "overhangs stay closed until the lidar sees them")
        size = float(self.param("voxel_size"))
        keys = np.floor(data["voxels"] / size).astype(np.int64)
        packed = ((keys[:, 0] + 100000) * 200000 + (keys[:, 1] + 100000)) * 200000 + (keys[:, 2] + 100000)
        self.voxels = set(packed.tolist())
        self.loaded = True
        self.get_logger().info(f"Loaded {len(self.heights)} layers and {len(self.voxels)} voxels from {path}")


def main(args=None):
    rclpy.init(args=args)
    node = LayerMapper()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
