# A drone and a KUKA arm deliver a package

Two robots work together in a simulated warehouse, with ROS 2 Humble and Gazebo Fortress. A
**quadcopter** has to fetch a package from a **KUKA arm**, but two walls stand between them. Each wall
has a single opening, at a different height: the drone has to find them and fly through.

1. The drone takes off from its station, a green cross, without a map. It looks around with its
   lidar, builds the map and plans a path through the openings.
2. It finds the white cross on the arm's table with its camera and lands on it.
3. The arm finds a red cube with its own camera, picks it up and puts it in the drone's tray.
4. The drone weighs the cube, takes off and flies back to its station.

The drone knows only roughly where the arm is. After the first flight the map is saved, and the next
missions go straight there.

## How it works

| What | How |
|---|---|
| Where am I? | IMU and 3D lidar in a Kalman filter written for this project; slam_toolbox (or AMCL on the saved map) places the drone in the map |
| Which way? | Nav2, with a map for each of several flight heights: the planner chooses when to climb and descend |
| Flying | Own controller: velocity, attitude and turning rate loops that set the speed of the four rotors |
| Vision | Colour and shape, no markers: crosses for the landings, cube and gripper for the arm |
| Arm | Own computed-torque controller and Cartesian planner |
| Working together | The drone tells the arm where its tray is, the arm says "loaded", and a load cell under the tray confirms it |

On the course with the walls the drone gets nothing from Gazebo but its simulated sensors and motors.
Its true position is used only by a referee that measures the errors. What is still simplified: the
cube is fixed to the gripper and to the tray with a joint (`DetachableJoint`) instead of being held by
friction, and the sensors are cleaner than real ones.

## Run it from scratch

You need Linux with a desktop, [Docker](https://docs.docker.com/engine/install/), git, and about 10 GB
of disk. ROS and Gazebo are in the Docker image. Commands marked *host* run on your computer, the
others inside the container.

**1. Download the project** (*host*). The second script fetches the warehouse model, 82 MB.

```bash
git clone https://github.com/Cloti333/robotics_lab_project.git
cd robotics_lab_project
./scripts/fetch_depot_model.sh
```

**2. Build the Docker image** (*host*). The first time it downloads several GB.

```bash
docker build -t rl_image --build-arg USER_ID=$(id -u) --build-arg GROUP_ID=$(id -g) .
```

**3. Start the container** (*host*), from the project folder. `xhost` lets it open windows on your
screen, until you log out or run `xhost -local:`.

```bash
xhost +local:
docker run -it --name rl_cont --privileged --net=host --ipc=host \
  -e DISPLAY=$DISPLAY -v /tmp/.X11-unix:/tmp/.X11-unix:ro \
  -v "$PWD":/home/user/ros2_ws/src rl_image
```

Later, `docker start -ai rl_cont` opens the same container again, and `docker exec -it rl_cont bash`
opens another terminal in it.

**4. Build the workspace** (container)

```bash
cd ~/ros2_ws
colcon build --cmake-args -DAMENT_CMAKE_SYMLINK_INSTALL=0
source install/setup.bash
```

**5. First mission: explore and build the map.** The map is saved in
`test_results/obstacle_course/maps`, over the one of the flight before.

```bash
ros2 launch delivery_mission obstacle_course.launch.py rviz:=true
```

**6. Next missions: fly on the saved map**

```bash
ros2 launch delivery_mission obstacle_course.launch.py nav_mode:=map rviz:=true
```

The mission is over when the log says `HOME: landed on the green cross`; the `REFEREE` lines then give
times and errors. Close it with `Ctrl+C`. In RViz the orange trail is the drone's position from IMU and
lidar alone, the cyan one is the position in the map, and the text above the drone is the distance
between them. Without windows (`gui:=false`) the simulation is faster.

### The warehouse without walls

The first version of the mission, in the open warehouse. Its map is in the repository (`drone_maps/`),
so it can start with `map`. It uses Gazebo's exact position and flight controller, not the drone's own.

```bash
ros2 launch delivery_mission delivery.launch.py nav_mode:=map

# Explore without a map. Give it another folder, or it overwrites drone_maps/
ros2 launch delivery_mission delivery.launch.py nav_mode:=explore map_dir:=$HOME/ros2_ws/src/drone_maps_new

# Maps and planned path, in a second terminal
rviz2 -d ~/ros2_ws/src/drone_navigation/config/drone_nav.rviz --ros-args -p use_sim_time:=true
```

Last test of each mission (13 December 2026, with the Gazebo and RViz windows open):

| | Explore | Saved map |
|---|---|---|
| White cross, landing error | 2 mm | 2 mm |
| Cube in the tray, distance from its centre | 7 mm | 8 mm |
| Green cross, landing error | 8 mm | 6 mm |
| Time from take-off to home, wall clock | 12 min 41 s (exploration: 8 min 56 s) | 3 min 52 s |

### If something goes wrong

- **"Another Gazebo simulation is still running"**: an earlier launch did not close. Close it, or in the
  container run `pkill -9 -f "ign gazebo"`, then launch again.
- **The drone has not taken off after about a minute**: Gazebo froze at start-up, which happens now and
  then. `Ctrl+C` and launch again.
- **No window opens**: run `xhost +local:` again on the host, and check that `DISPLAY` is the same there
  and in the container.
- **Very slow**: plug in the laptop charger, and start the container with `--ipc=host`.

More details: [drone and delivery mission](quadcopter_description/README.md),
[drone navigation and maps](drone_navigation/README.md), [arm on its own, step by step](RUN_SIMULATION.md).

## Packages

| Package | Contents |
|---|---|
| `kuka_description` | KR70 R2100 URDF, Robotiq gripper mount, `tcp` frame, ros2_control + Gazebo plugins (`kr70_r2100_ros2_control.xacro`) |
| `kuka_gazebo` | Worlds (`depot`: warehouse with the KUKA cell, default; `obstacle`: the same with the two walls; `empty`: table only), RGB-D camera, red cube, bringup launch files |
| `kuka_vision` | Markerless vision: `/cube/position` and `/gripper/position` from the RGB-D camera |
| `kuka_control` | `kuka_control/ComputedTorqueController` (ros2_control effort controller plugin, KDL inverse dynamics) and `cartesian_planner` (action server `/move_to_pose`) |
| `drone_control` | `flight_controller`: from velocity commands to the speed of the four rotors, from the drone's own estimate |
| `kuka_interfaces` | `MoveToPose.action` |
| `kuka_task` | `pick_cube`: open, approach, close, lift sequence driven by vision; `load_drone`: loads the cube on the landed drone |
| `quadcopter_description` | Quadcopter URDF (IMU, 3D lidar, downward camera, load cell under the tray, payload detachable joint), spawn launch |
| `delivery_mission` | The missions: `obstacle_course.launch.py` (with the walls) and `delivery.launch.py` (without), the cross detector, and `payload_scale`, which weighs the cube |
| `drone_maps` (not a package) | The saved map of the depot, used by `nav_mode:=map` |
| `drone_navigation` | Drone localization, mapping and navigation: `inertial_odom` (IMU + lidar), 3D lidar sliced into flight heights, slam_toolbox, camera-coverage exploration, AMCL on the saved map, Nav2 with the shortest path over all the heights, 3D voxel map ([README](drone_navigation/README.md)) |

All the dependencies are in the [Dockerfile](Dockerfile). Gazebo Fortress 6.15 or newer is needed for the
detachable-joint attach topic (`ign gazebo --version`).

## The arm on its own

1. Launch the whole pick

    ```bash
    ros2 launch kuka_gazebo kuka_bringup.launch.py
    ```

    Gazebo starts paused, the controllers are loaded, and after `unpause_delay` seconds the simulation is unpaused so the effort controller holds the arm from the first physics step. The `pick_cube` node then runs the sequence and prints `PICK RESULT: SUCCESS` or `FAILURE`.

    Main launch arguments:
    - `world`: `depot` (default) or `empty`
    - `cube_x`, `cube_y`, `cube_z`: red cube spawn position [defaults: 0.9, 0.35, 0.02]
    - `position_x`, `position_y`, `orientation_yaw`: robot spawn pose
    - `gripper_name`: `robotiq_2f_85` (default, needed for the pick), `robotiq_2f_140` or `''`
    - `run_pick` (true): run the pick node; set false to drive `/move_to_pose` yourself
    - `auto_start` (true), `unpause_delay` (4.0 s)
    - `time_law` (`quintic` or `trapezoidal`), `max_linear_speed` (0.15 m/s)
    - `visual_correction` (true): correct the grasp with the camera-measured gripper position
    - `use_detachable_joint` (true): weld the cube to the gripper after closing
    - `tcp_offset` (0.135 m): gripper base to finger-pad center
    - `use_ros2_control` (true): set false to only display the robot

2. Vision topics

    ```bash
    ros2 topic echo /cube/position      # geometry_msgs/PointStamped, world frame
    ros2 topic echo /gripper/position   # geometry_msgs/PointStamped, world frame
    ros2 run rqt_image_view rqt_image_view /cube/debug_image
    ```

    - Cube: HSV threshold of the red hue band, largest blob, then the blob pixels are back-projected with the depth image; the top face (points within 6 mm of the highest point) gives the cube center (top-face median minus half the cube size). Without depth it falls back to intersecting the blob-centroid ray with the plane z = 0.02.
    - Gripper center: low-saturation (gray/black Robotiq) pixels are back-projected with depth, the connected component farthest from the robot base is kept, and the median of its lowest 3 cm (the fingertips, since the gripper points down) raised by `tip_to_center` gives the point between the finger pads.

    The camera pose and field of view in `kuka_vision/launch/cube_vision.launch.py` must match the camera in `kuka_gazebo/world/depot_world.sdf` and `empty_world.sdf` (RGB on `/overhead_camera/image`, depth on `/overhead_camera/depth_image`). In the depot, red blobs outside the arm's workspace box (`workspace_min`, `workspace_max` of `cube_detector`), such as bricks and barrels, are ignored.

3. Effort control

    `arm_controller` is a ros2_control controller plugin claiming the `effort` command interfaces of joint_1..joint_6 and running at 1 kHz inside the controller manager. Control law (joint-space inverse dynamics, KDL `ChainDynParam`):

    ```
    tau = M(q) (qdd_d + Kd (qd_d - qd) + Kp (q_d - q)) + C(q, qd) qd + g(q)
    ```

    Gains are in `kuka_control/config/controllers.yaml` (Kp = 400, Kd = 40, i.e. critically damped error dynamics with wn = 20 rad/s). The reference is a `trajectory_msgs/JointTrajectory` on `/arm_controller/joint_trajectory`, interpolated with quintic Hermite polynomials. Tracking data for plots is published on `/arm_controller/state` (`desired`, `actual`, `error`, applied torque in `actual.effort`):

    ```bash
    ros2 run plotjuggler plotjuggler   # e.g. /arm_controller/state/error/positions[*]
    ```

    The gripper uses `position_controllers/GripperActionController` (`/gripper_controller/gripper_cmd`); the other finger joints follow through ign_ros2_control mimic joints.

4. Cartesian planning

    `cartesian_planner` offers the `/move_to_pose` action (`kuka_interfaces/action/MoveToPose`). It plans a straight line for the TCP with SLERP orientation and a quintic (or trapezoidal) time law, converts every 10 ms sample with KDL IK (`q`), the Jacobian (`qd = J^-1 v`) and the Jacobian derivative (`qdd = J^-1 (a - Jdot qd)`), and sends the joint trajectory to the controller. Feedback and result report the TCP error from forward kinematics. The planned path is on `/cartesian_planner/planned_path` (nav_msgs/Path) for RViz. Example:

    ```bash
    ros2 action send_goal /move_to_pose kuka_interfaces/action/MoveToPose \
      "{target: {header: {frame_id: base_link}, pose: {position: {x: 1.0, y: 0.2, z: 0.4}, orientation: {x: 0.7071, y: 0.7071, z: 0.0, w: 0.0}}}, duration: 0.0}" --feedback
    ```

5. Pick sequence (`kuka_task/pick_cube`)

    home pose, read the cube from vision (1 s median), open the gripper, move 20 cm above the cube, visual correction (kinematic TCP vs `/gripper/position`, applied only below 3 cm), descend, close, attach (detachable joint), lift 25 cm. Success = the cube seen by the camera rose by at least half the lift and lies within 6 cm of the TCP.

    Note on the detachable joint: Fortress releases up to 6.17 attach the cube to `link_6` as soon as the simulation starts (no `initial_attach` option), so the pick node detaches it once at startup and attaches it again after closing the fingers.

6. Launch Multiple Kuka

    Modify `robot_list` in [multi_kuka_bringup.launch.py](./kuka_gazebo/launch/multi_kuka_bringup.launch.py) and run `ros2 launch kuka_gazebo multi_kuka_bringup.launch.py`. These robots are spawned without controllers.

## Depot world

`kuka_gazebo/world/depot_world.sdf` puts the KUKA cell (table, arm, overhead camera) in the empty half of the OpenRobotics **Depot** warehouse, taken from the `husky_depot` world. The floor is at z = -0.8, so the tabletop stays at z = 0 and none of the arm's coordinates changed. The depot is shifted by +9 m in x: depot-frame (x, y) = world (x - 9, y). Its simplified collision boxes (walls, box stacks, pillars, shelf posts) come with it. The Husky of the original world is not included.

The depot model (Open Robotics, CC BY 4.0, 101 MB) is not in the repository. Run `scripts/fetch_depot_model.sh` once and build again: it saves the model in `kuka_gazebo/models/depot`, and Gazebo needs no internet. Without it everything still works, but Gazebo downloads 82 MB in every new container, and its window does not respond until it is done.

## The course with the walls in detail

The depot with two walls of boxes between the drone station and the arm. Each wall has one
opening, at a different height (3.4 m and 2.3 m above the floor) and off to one side.
`ros2 run drone_navigation course_check` checks the layout: a ground robot cannot reach the
arm, and neither can a drone that stays at one height.

```bash
# Explore: scan up and down, plan, fly as far as the map goes, scan again. Saves the map.
ros2 launch delivery_mission obstacle_course.launch.py
# Same mission on the saved map, without scans
ros2 launch delivery_mission obstacle_course.launch.py nav_mode:=map
```

The drone gets nothing from Gazebo but its sensors and motors, as a real one would:

1. `inertial_odom` (drone_navigation) works out position, speed and attitude from a noisy IMU and
   the lidar: a Kalman filter that predicts with the IMU, matches every lidar cloud against the
   surfaces seen before, and takes the height from the floor.
2. slam_toolbox (AMCL on the saved map) places the drone in the map, where Nav2 plans.
3. `flight_controller` (drone_control) turns velocity commands into the speed of the four rotors,
   250 times a second: velocity, attitude and turning rate loops, then the mixer. Without an
   estimate it levels and sinks, and after 3 s it stops the motors. `own_controller:=false` uses
   Gazebo's controller instead, which reads the true attitude and speed.
4. A load cell under the tray weighs the cube (`payload_scale`, `/quadcopter/payload/mass`). The
   drone takes off again when the arm says "loaded", which means it is out of the way, and the
   scale shows more than half the cube's 50 g. If the arm says "loaded" and the scale shows
   nothing, the drone goes home without the cube.

Only the referee sees the true pose (`/referee/ground_truth`), to measure the errors. One flight
each, with the windows open (simulated time):

| | Exploring | Saved map |
|---|---|---|
| Time, distance | 183 s, 91 m | 123 s, 61 m |
| From the centre of the white / green cross | 12 / 6 mm | 4 / 8 mm |
| Smallest distance from an obstacle | 38 cm | 23 cm |
| Position error in x and y, mean / largest | 7 / 14 cm | 12 / 29 cm |
| Height error, mean / largest | 3 / 25 mm | 2 / 52 mm |
| Heading error, mean / largest | 0.4 / 1.1 deg | 0.8 / 3.1 deg |

RViz (`rviz:=true`) draws two trails of the drone: orange from IMU and lidar alone, cyan with the
map (slam_toolbox or AMCL), and above the drone the distance between them. On this course the
first one is the more exact: 1.1 to 1.6 cm mean error against the true position in five flights,
8 to 14 cm with the map, whose cells are 5 cm and which is itself a little bent. So the distance
between the trails is mostly the error of the map, not the drift of the odometry. Over longer
flights the odometry drifts without limit, and the map does not.

The largest height errors are at the touchdown and last a fraction of a second. The other
missions (`navigation.launch.py`, the plain delivery) still use Gazebo's exact odometry and its
controller.

Speed: without windows it is fastest (`gui:=false`); `rviz:=true` opens RViz too. Other options:
`arm_speed`, `drone_speed`, `near_speed` (next to an obstacle), `climb_speed`, `sweep_speed`, `lidar_rate`, `idle_rate` (Hz of a sensor that is paused) and
`pause_lidar` (slow from the touchdown to the next take-off). Start the container with
`--ipc=host`: its default 64 MB of shared memory are soon full, and then camera images get lost.
Plug in the laptop charger: on battery the CPU runs at less than half its speed.

The world is generated by `kuka_gazebo/scripts/make_obstacle_world.py`.

## License
This project is licensed under the Apache 2.0 License. See the [LICENSE](./LICENSE) file for details.


## Acknowledgements
- The **arm simulation** this project started from: [KUKA-ROS2](https://github.com/REZ3LIET/KUKA-ROS2).
- The **URDF model** for the KUKA robot was taken from the [kuka_robot_descriptions repository](https://github.com/kroshu/kuka_robot_descriptions). Specifically, it is located in `kuka_robot_descriptions/kuka_iontec_support/urdf/`. 
- The **descriptions of Robotiq grippers** were taken from the [PickNik Robotics' GitHub repository](https://github.com/PickNikRobotics/ros2_robotiq_gripper/tree/main).
- [ROS 2](https://index.ros.org/doc/ros2/) for the framework and tools supporting robot development.
- [Gazebo](https://gazebosim.org/docs/latest/getstarted/) for the simulation environment.


Thank you to the original authors for providing these valuable resources.
