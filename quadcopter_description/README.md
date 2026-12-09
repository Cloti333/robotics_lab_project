# quadcopter_description

X-configuration quadcopter (about 470 mm motor to motor, 266 mm propellers, 1.13 kg) built from the CAD parts in `~/Downloads/quadcopter_CAD`. The STEP files were converted to the STL meshes in `meshes/` (millimetres, scaled by 0.001 in the URDF).

## Files

| File | Content |
|---|---|
| `urdf/quadcopter.urdf.xacro` | Top-level model. Args: `namespace` (quadcopter), `payload_model` (red_cube), `payload_link` (cube_link), `use_camera` (true) |
| `urdf/quadcopter_macro.xacro` | Links, inertias and the Gazebo Fortress systems |
| `launch/spawn_quadcopter.launch.py` | Spawns the drone, starts `robot_state_publisher` and the ROS-Gazebo bridges |

## Model

* `base_link` is the centre of the bottom plate, x forward, z up. The feet are 52 mm below it.
* Colours follow the original kit: the two front arms (`rotor_0`, `rotor_2`) are red, the two rear arms are white, and plates, motors, propellers, battery and tray are black.
* The rotors are `rotor_0..3` (front-right ccw, back-left ccw, front-left cw, back-right cw), driven by `MulticopterMotorModel`. Max thrust is 34 N, so the thrust-to-weight ratio is about 3 empty, or 2 with a 0.5 kg payload.
* `MulticopterVelocityControl` takes a velocity command and handles attitude and thrust.
* `payload_link` is the centre of the 11 x 11 cm tray on the top plate, which has a 12 mm rim. It sits inside the propeller disks, so a box placed there by the KUKA does not touch the props. A `DetachableJoint` welds the payload model to the drone on request.
* An optional downward camera (`camera_link`, 75 mm ahead of and 25 mm below `base_link`; `camera_optical_frame`) runs at 320x240 and 10 Hz with a 1.2 rad field of view. The delivery mission uses it to find the ArUco landing pad.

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
| `/quadcopter/odom` | nav_msgs/Odometry | ground-truth odometry |
| `/quadcopter/payload/attach`, `/detach` | std_msgs/Empty | weld / release the payload |
| `/quadcopter/payload/attach_state` | std_msgs/String | `attached` / `detached` |
| `/quadcopter/camera/image`, `camera_info` | sensor_msgs | downward camera |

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

1. `kuka_bringup` starts the world (paused), the KUKA with its gripper, the overhead camera and the red cube at `cube_x`, `cube_y` (0.9, 0.35). The KUKA's own pick node is off.
2. A 0.25 m ArUco pad (`DICT_4X4_50`, id 0, 0.20 m marker) is spawned on the table in front of the arm at `pad_x`, `pad_y` (1.3, 0.0).
3. The drone is spawned on the floor off the table at `drone_x`, `drone_y`, `drone_z` (2.4, -1.6, -0.73) while the world is still paused, and its payload joint is released.
4. `drone_mission` (node in `delivery_mission`) flies it:

| State | What the drone does |
|---|---|
| `WAIT` | waits for the camera and the sim clock |
| `TAKEOFF` | climbs to `cruise_height` (0.9 m above the table) over its start point |
| `TRANSIT` | flies to the pad's nominal position |
| `SEARCH` | descends to 0.6 m above the table until the marker is in view |
| `ALIGN` | **vision**: estimates the marker's world position from its own camera (`estimatePoseSingleMarkers` plus odometry) and centres on it within 2 cm for 1.5 s |
| `LAND` | descends at 0.25 m/s on the camera estimate; touchdown when it stops just above the pad |
| `LANDED` | disarms, checks that it landed within 5 cm of the marker, publishes the tray pose |
| `FAILED` | landed too far from the marker, or lost it |

5. `load_drone` (node in `kuka_task`) waits for `landed`, picks the cube with the overhead-camera vision, places it in the tray, opens the gripper, welds the cube to the drone (`/quadcopter/payload/attach`), goes home and checks with the camera that the cube is in the tray.

### How the arrival is communicated

The state, pad, tray and delivery topics are latched (transient local), so a node started later still gets the last value.

| Topic | Type | Content |
|---|---|---|
| `/quadcopter/mission_state` | std_msgs/String | `wait`, `takeoff`, `transit`, `search`, `align`, `land`, `landed`, `failed` |
| `/quadcopter/landing_pad` | geometry_msgs/PoseStamped | marker position measured by the drone's camera (world frame) |
| `/quadcopter/tray_pose` | geometry_msgs/PoseStamped | tray centre after touchdown (world frame), the place target for the arm |
| `/quadcopter/camera/aruco_debug` | sensor_msgs/Image | camera image with the detected marker drawn (published only when someone subscribes) |
| `/delivery/state` | std_msgs/String | arm side, final result: `loaded` or `failed` |

The arrival is accepted only if both checks pass: the drone centred on the marker with its own camera, and it touched down within 5 cm of that measured position. Only then is `landed` published.

### Launch arguments

`pad_x`, `pad_y`, `cube_x`, `cube_y`, `drone_x`, `drone_y`, `drone_z`, `drone_yaw`, `cruise_height`, `unpause_delay` (8 s, to leave time for the drone spawn), `gui`.

### Expected log lines

```
[drone_mission]: Centred over the marker at (1.300, 0.001, -0.007) (camera estimate)
[drone_mission]: LANDED on the marker (11 mm from its centre). Tray at (1.311, 0.001, 0.063): ready for the payload
[load_drone]: PICK RESULT: SUCCESS (cube raised 245 mm, 5 mm from the TCP)
[load_drone]: DELIVERY LOADING RESULT: SUCCESS (cube 2 mm from the tray centre, 21 mm above the tray floor, drone joint attached)
```

These are from the tested run on 9 December 2026 (headless, Fortress 6.18). The final scene is in `test_results/delivery_loaded.png`.

### Notes from testing

* **ArUco detection on the small camera image.** The 320x240 render draws the marker without anti-aliasing, so OpenCV sometimes rejects it, and in one run the drone hovered 1 cm off centre waiting for a detection. The node now retries on a lightly blurred copy, then on a 2x upscaled one.
* **The drone in the KUKA's vision.** The red front arms and black body could be mistaken for the cube or the gripper. `detect_cube` rejects blobs wider than 8 cm (`max_blob_extent`), and `detect_gripper` ignores points within 0.45 m of the drone below 0.2 m (`exclude_odom_topic`).
* **Long Cartesian moves.** The planner occasionally rejects the long move from home to the cube (IK residual over 1 mm). `load_drone` retries once, then goes through a midpoint.
* **Cube position.** At (0.85, 0.55) the arm could not reach the pre-grasp pose, so the default cube position is the one the KUKA pick was validated at, (0.9, 0.35).
