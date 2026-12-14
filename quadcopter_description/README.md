# quadcopter_description

X-configuration quadcopter (about 470 mm motor to motor, 266 mm propellers, 1.13 kg) built from the CAD parts in `~/Downloads/quadcopter_CAD`. The STEP files were converted to the STL meshes in `meshes/` (millimetres, scaled by 0.001 in the URDF).

## Files

| File | Content |
|---|---|
| `urdf/quadcopter.urdf.xacro` | Top-level model. Args: `namespace` (quadcopter), `payload_model` (red_cube), `payload_link` (cube_link), `use_camera` (true), `use_lidar` (true) |
| `urdf/quadcopter_macro.xacro` | Links, inertias and the Gazebo Fortress systems |
| `launch/spawn_quadcopter.launch.py` | Spawns the drone, starts `robot_state_publisher` and the ROS-Gazebo bridges |

## Model

* `base_link` is the centre of the bottom plate, x forward, z up. The feet are 52 mm below it.
* Colours follow the original kit: the two front arms (`rotor_0`, `rotor_2`) are red, the two rear arms are white, and plates, motors, propellers, battery and tray are black.
* The rotors are `rotor_0..3` (front-right ccw, back-left ccw, front-left cw, back-right cw), driven by `MulticopterMotorModel`. Max thrust is 34 N, so the thrust-to-weight ratio is about 3 empty, or 2 with a 0.5 kg payload.
* `MulticopterVelocityControl` takes a velocity command and handles attitude and thrust, from the true state. With `own_controller:=true` it is left out and `drone_control/flight_controller` commands the motors from the drone's own estimate (obstacle course).
* A load cell between the tray and the body: the payload is welded to the tray, so its weight goes through the cell. Noise 0.02 N (2 g) and an unknown zero, which `delivery_mission/payload_scale` removes when the drone lands; that node publishes the mass. The world file needs the `ForceTorque` and `Imu` systems.
* An IMU at the centre of `base_link`, 250 Hz on `/quadcopter/imu`, with noise and a constant bias; no orientation.
* `payload_link` is the centre of the 11 x 11 cm tray on the top plate, which has a 12 mm rim. It sits inside the propeller disks, so a box placed there by the KUKA does not touch the props. A `DetachableJoint` welds the payload model to the drone on request.
* An optional downward camera (`camera_link`, 75 mm ahead of and 25 mm below `base_link`; `camera_optical_frame`) runs at 320x240 and 10 Hz with a 1.2 rad field of view. The delivery mission uses it to find the white landing cross.
* An optional 3D lidar (`lidar_link` on a short mast, 90 mm behind and 80 mm above `base_link`): `gpu_lidar` with 360 x 16 beams, vertical field -45° to +15°, 0.4 to 20 m, 10 Hz, published as `sensor_msgs/PointCloud2` on `/quadcopter/lidar/points`. `drone_navigation` uses it for SLAM, the flight-layer maps and obstacle avoidance.

## Run

Drone alone, in the KUKA world:

```bash
ros2 launch quadcopter_description spawn_quadcopter.launch.py start_gazebo:=true
```

Into a simulation that is already running (spawn it while the world is still paused, see below):

```bash
ros2 launch quadcopter_description spawn_quadcopter.launch.py x:=1.0 y:=-0.5
```

Fly it:

```bash
ros2 topic pub --once /quadcopter/enable std_msgs/msg/Bool "{data: true}"
ros2 topic pub -r 10 /quadcopter/cmd_vel geometry_msgs/msg/Twist "{linear: {z: 0.5}}"
```

| Topic | Type | Direction |
|---|---|---|
| `/quadcopter/enable` | std_msgs/Bool | arm / disarm the velocity controller |
| `/quadcopter/cmd_vel` | geometry_msgs/Twist | velocity command (linear, angular.z = yaw rate) |
| `/quadcopter/odom` | nav_msgs/Odometry | ground-truth odometry (`truth_topic` gives it another name) |
| `/quadcopter/imu` | sensor_msgs/Imu | gyroscope and accelerometer |
| `/quadcopter/payload/force` | geometry_msgs/WrenchStamped | load cell under the tray |
| `/quadcopter/payload/mass` | std_msgs/Float64 | kg on the tray (from `payload_scale`) |
| `/quadcopter/payload/attach`, `/detach` | std_msgs/Empty | weld / release the payload |
| `/quadcopter/payload/attach_state` | std_msgs/String | `attached` / `detached` |
| `/quadcopter/camera/image`, `camera_info` | sensor_msgs | downward camera |
| `/quadcopter/lidar/points` | sensor_msgs/PointCloud2 | 3D lidar (frame `quadcopter/lidar_link`) |

TF frames are prefixed with `quadcopter/`, so they don't clash with the KUKA's `base_link`.

## Known behaviour (Fortress 6.18)

* **Payload welded at startup.** `DetachableJoint` ignores `initial_attach` and welds the payload model as soon as the drone and the payload both exist. The launch file sends a detach right after spawning. If the world is already running at that moment, the weld can yank the cube across the table first, so spawn the drone while the world is paused (as `kuka_bringup` does for the arm). The same happens if the payload model is spawned after the drone.
* **The velocity controller has no integral term.** With no payload, hover holds altitude exactly. With an extra mass that the controller doesn't know about, the drone sinks at a constant rate (0.18 m/s with the 50 g red cube). The navigation layer should close a position loop with integral action, or add a vertical feed-forward when carrying a box.

## Delivery mission (drone + KUKA)

The `delivery_mission` package runs the whole collaborative task in one launch file:

```bash
ros2 launch delivery_mission delivery.launch.py            # with the Gazebo window
ros2 launch delivery_mission delivery.launch.py gui:=false # headless
```

What happens:

1. `kuka_bringup` starts the depot world (paused), the KUKA with its gripper, the overhead camera and the red cube at `cube_x`, `cube_y` (0.9, 0.35). The KUKA's own pick node is off.
2. A white cross (0.30 m arms, 0.08 m wide, painted on the table) is spawned in front of the arm at `pad_x`, `pad_y` (1.3, 0.0).
3. The drone station, a 1 x 1 m table with a green cross, is spawned past the depot racks at `drone_x`, `drone_y` (20.5, 1.3), and the drone on its green cross (`drone_z` 0.06, facing the KUKA), while the world is still paused, and its payload joint is released.
4. `drone_mission` (node in `delivery_mission`) flies it. How it gets to the cross depends on `nav_mode`:

* `explore` (default, first mission): no map. The drone takes off to the exploration layer (2.9 m), slam_toolbox builds the map from the lidar and `coverage_explorer` sends Nav2 goals until the camera finds the white cross. After the loading it flies back to the green cross on the map it built, and saves the maps and both cross positions in `map_dir`.
* `map` (later missions): loads the saved maps, localises with AMCL and flies straight to the remembered white cross, then back to the green one.
* `route`: the old fixed `waypoints` route, no Nav2.

In the Nav2 modes every leg picks one of the flight layers (0.9, 1.4, 1.9, 2.4, 2.9 m): Nav2 plans the path at each of them and the shortest 3D path wins. The drone then climbs to it, and lets Nav2 plan and avoid obstacles in that layer. See [drone_navigation/README.md](../drone_navigation/README.md).

| State | What the drone does |
|---|---|
| `WAIT` | waits for the camera, the sim clock and (Nav2 modes) the navigation stack |
| `TAKEOFF` | climbs above the station (to `cruise_height` in route mode, to the exploration layer in explore mode) |
| `TRANSIT` | route mode: flies the `waypoints` at up to `transit_speed` (1.5 m/s) |
| `EXPLORE` | explore mode: the explorer drives Nav2 until the camera has seen the white cross for 3 frames in a row |
| `PLAN` | hovers (or waits on the station) while Nav2 compares the paths at every height |
| `CLIMB`, `NAV` | change to the chosen flight height, then follow Nav2 to the approach point (0.9 to 1.8 m from the cross) |
| `DESCEND`, `APPROACH` | down to `approach_height` (0.9 m above the table), then over the cross |
| `SEARCH` | descends to 0.6 m above the table until the cross is in view |
| `ALIGN` | **markerless vision**: finds the cross by colour and shape, intersects its outline with the table plane (camera pose from odometry) to get its world position, and centres on it within 2 cm for 1.5 s |
| `LAND` | descends at 0.25 m/s on the camera estimate; touchdown when it stops just above the table |
| `LANDED` | disarms, checks that it landed within 5 cm of the cross, publishes the tray pose, waits for `/delivery/state` = `loaded` |
| `DEPART` | takes off with the cube and starts the leg back to the green cross (same `CLIMB` ... `LAND` states) |
| `HOME` | landed on the green cross; maps and cross positions saved |
| `FAILED` | landed too far from the cross, lost it, or Nav2 failed after `nav_retries` |

### White-cross detector

`delivery_mission/cross_detector.py` (numpy + OpenCV only, no fiducial library):

1. HSV threshold for white (saturation at most 50, value at least 190), then opening and closing.
2. Every external contour that does not touch the image border is a candidate.
3. The outline is back-projected ray by ray onto the table plane z = `table_z` + 2 mm, with the camera pose from the odometry. The shape tests are then in metres, independent of the height and of a small tilt.
4. Shape tests for a plus sign with arm length L = 0.30 m and width w = 0.08 m: enclosing-circle diameter close to sqrt(L² + w²), area close to 2Lw - w², solidity (area over convex-hull area) close to 0.63, and area centroid at the centre of the enclosing circle (rejects L and T shapes, squares, floor glare).
5. The outline must overlap an ideal plus sign by at least 60 % (intersection over union, best angle). This rejects light patches and reflections on the floor.
6. The best candidate's area centroid on the plane is the landing point.

The same detector finds the green cross on the way home, with a green HSV range (hue 35 to 85, saturation at least 100) instead of the white one; while looking for the white cross the green one is ignored. Watch the detector with `ros2 run rqt_image_view rqt_image_view /quadcopter/camera/cross_debug`: the accepted cross is outlined in green, rejected white blobs in red.

5. `load_drone` (node in `kuka_task`) waits for `landed`, picks the cube with the overhead-camera vision, places it in the tray, opens the gripper, welds the cube to the drone (`/quadcopter/payload/attach`), goes home and checks with the camera that the cube is in the tray.

### How the arrival is communicated

The state, pad, tray and delivery topics are latched (transient local), so a node started later still gets the last value.

| Topic | Type | Content |
|---|---|---|
| `/quadcopter/mission_state` | std_msgs/String | the state names above in lower case (`landed` stays published until the drone leaves) |
| `/quadcopter/landing_pad` | geometry_msgs/PoseStamped | white-cross position measured by the drone's camera (world frame) |
| `/quadcopter/tray_pose` | geometry_msgs/PoseStamped | tray centre after touchdown (world frame), the place target for the arm |
| `/quadcopter/camera/cross_debug` | sensor_msgs/Image | camera image with the detected cross drawn (published only when someone subscribes) |
| `/delivery/state` | std_msgs/String | arm side, final result: `loaded` or `failed` |

The arrival is accepted only if both checks pass: the drone centred on the white cross with its own camera, and it touched down within 5 cm of that measured position. Only then is `landed` published.

### Launch arguments

| Argument | Default | Meaning |
|---|---|---|
| `world` | depot | `depot` warehouse or `empty` (table only) |
| `nav_mode` | explore | `explore`, `map` or `route` (see above) |
| `map_dir` | ~/ros2_ws/src/drone_maps | where maps and cross positions are saved and loaded; exploring overwrites what is there |
| `layer_heights` | `0.9 1.4 1.9 2.4 2.9` | flight layers, world z [m]; with a saved map, the heights it was recorded for |
| `explore_layer` | -1 | layer index used while exploring (-1: the highest) |
| `pad_x`, `pad_y` | 1.3, 0.0 | white cross on the KUKA table |
| `cube_x`, `cube_y` | 0.9, 0.35 | red cube |
| `drone_x`, `drone_y`, `station_z` | 20.5, 1.3, 0.0 | drone station (green cross) |
| `drone_z`, `drone_yaw` | 0.06, 3.1416 | drone spawn on the station |
| `cruise_height` | 3.0 | route mode: take-off height above the tables [m] |
| `waypoints` | `2.4,-1.6,3.0; 2.4,-1.6,0.9` | route mode: route after take-off, world frame |
| `approach_height` | 0.9 | height of the last leg to the cross [m] |
| `transit_speed` | 1.5 | max horizontal speed on the route [m/s] |
| `unpause_delay` | 8.0 | s, leaves time to spawn the cross, the station and the drone |
| `gui` | true | open the Gazebo window |

The old layout (drone on the floor next to the table, no depot) is still available:

```bash
ros2 launch delivery_mission delivery.launch.py world:=empty nav_mode:=route drone_x:=2.4 drone_y:=-1.6 \
  station_z:=-0.8 drone_z:=-0.73 drone_yaw:=0.0 cruise_height:=0.9 waypoints:=""
```

(`station_z:=-0.8` buries the station's table in the floor, so only its green cross sits on the floor.)

### Expected log lines

Saved-map mission, 13 December 2026 (shortened):

```
[drone_mission]: Heights compared for the leg to the white cross (1.2 s), approach point (2.25, 0.05):
[drone_mission]:   z = 1.9 m: Nav2 path 20.49 m + vertical 2.85 m = 23.34 m  <- shortest
[drone_mission]: LANDED on the white cross (2 mm from its centre). Tray at (1.302, 0.000, 0.063): ready for the payload
[load_drone]: PICK RESULT: SUCCESS (cube raised 245 mm, 5 mm from the TCP)
[load_drone]: DELIVERY LOADING RESULT: SUCCESS (cube 8 mm from the tray centre, ...)
[drone_mission]: Heights compared for the leg to the green cross (1.2 s), approach point (19.95, 0.55):
[drone_mission]:   z = 1.9 m: Nav2 path 20.36 m + vertical 2.09 m = 22.45 m  <- shortest
[drone_mission]: HOME: landed on the green cross (6 mm from its centre)
```

In explore mode there are also `White cross found by the camera at (1.30, -0.00): exploration stopped` and, at the end, `Maps: Saved layers.npz, ...`. Both modes have been tested in Gazebo in the depot world; the results are in the [course notes](../docs/obstacle_course.md#the-warehouse-without-walls).

### Notes from testing

* **The drone in the KUKA's vision.** The red front arms and black body could be mistaken for the cube or the gripper. `detect_cube` rejects blobs wider than 8 cm (`max_blob_extent`), and `detect_gripper` ignores points within 0.45 m of the drone below 0.2 m (`exclude_odom_topic`).
* **Long Cartesian moves.** The planner occasionally rejects the long move from home to the cube (IK residual over 1 mm). `load_drone` retries once, then goes through a midpoint.
* **Cube position.** At (0.85, 0.55) the arm could not reach the pre-grasp pose, so the default cube position is the one the KUKA pick was validated at, (0.9, 0.35).
