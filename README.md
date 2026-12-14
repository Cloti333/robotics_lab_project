# KUKA-ROS2 Gazebo-Fortress

## Overview

Two robots work together in a Gazebo Fortress warehouse, with ROS 2 Humble: a **quadcopter** finds a white cross on the table of a **KUKA arm** with its camera and lands on it, the arm picks a red cube with its own camera and puts it in the drone's tray, and the drone flies back to its station, marked with a green cross.

The drone navigates with Nav2. In the first mission it explores the unknown warehouse and builds the map; in the later ones it uses the saved map. Everything runs in simulation, there is no hardware integration.

## Quick start

In the ROS 2 Humble container, with this repository mounted as `~/ros2_ws/src`:

```bash
cd ~/ros2_ws && source /opt/ros/humble/setup.bash
colcon build --cmake-args -DAMENT_CMAKE_SYMLINK_INSTALL=0
source install/setup.bash

# Mission with the saved map (drone_maps/): straight to the white cross and back
ros2 launch delivery_mission delivery.launch.py nav_mode:=map

# First mission: explore without a map, then deliver. It saves a new map: give it another
# folder, or it overwrites drone_maps/
ros2 launch delivery_mission delivery.launch.py nav_mode:=explore map_dir:=$HOME/ros2_ws/src/drone_maps_new
```

To see the maps and the planned path in RViz, in a second terminal:

```bash
rviz2 -d ~/ros2_ws/src/drone_navigation/config/drone_nav.rviz --ros-args -p use_sim_time:=true
```

If the drone has not taken off after about a minute, Gazebo froze at start-up, which happens now and then: press `Ctrl+C` and launch again.

Last test of each mission (13 December 2026, with the Gazebo and RViz windows open):

| | Explore | Saved map |
|---|---|---|
| White cross, landing error | 2 mm | 2 mm |
| Cube in the tray, distance from its centre | 7 mm | 8 mm |
| Green cross, landing error | 8 mm | 6 mm |
| Time from take-off to home, wall clock | 12 min 41 s (exploration: 8 min 56 s) | 3 min 52 s |

Details: [drone and delivery mission](quadcopter_description/README.md), [drone navigation and maps](drone_navigation/README.md), [arm on its own, step by step](RUN_SIMULATION.md).

## Features

- **KUKA Robot Simulation**: View the KUKA arm and Robotiq gripper in Ignition Gazebo Fortress.
- **ROS 2 Integration**: Utilizes ROS 2 Humble for communication and control.
- **Robotiq Grippers**: It has Robotiq 2f-85 and 2f-140 integrated to it.
- **Documentation**: Includes configuration files, launch scripts, and example code to get started quickly.

## Prerequisites

Before you begin, ensure you have met the following requirements:

- **ROS 2 Humble**: Follow the [official ROS 2 installation guide](https://docs.ros.org/en/humble/Installation.html) to install ROS 2 Humble.

## Installation

1. **Clone the Repository**

    ```bash
    git clone https://github.com/REZ3LIET/KUKA-ROS2.git
    cd KUKA-ROS2
    ```

2. **Install Dependencies**

    Ensure you have all necessary dependencies installed:

    ```bash
    sudo apt-get update
    sudo apt-get install ros-humble-gz
    sudo apt-get install ros-humble-cv-bridge ros-humble-ros-gz-bridge ros-humble-message-filters python3-opencv
    ```

3. **Build the Workspace**

    Navigate to your ROS 2 workspace and build the project:

    ```bash
    cd your_ros2_workspace
    colcon build --cmake-args -DAMENT_CMAKE_SYMLINK_INSTALL=0
    ```

4. **Source the Workspace**

    ```bash
    source install/setup.bash
    ```

## Packages

| Package | Contents |
|---|---|
| `kuka_description` | KR70 R2100 URDF, Robotiq gripper mount, `tcp` frame, ros2_control + Gazebo plugins (`kr70_r2100_ros2_control.xacro`) |
| `kuka_gazebo` | Worlds (`depot`: warehouse with the KUKA cell, default; `empty`: table only), RGB-D camera, red cube, bringup launch files |
| `kuka_vision` | Markerless vision: `/cube/position` and `/gripper/position` from the RGB-D camera |
| `kuka_control` | `kuka_control/ComputedTorqueController` (ros2_control effort controller plugin, KDL inverse dynamics) and `cartesian_planner` (action server `/move_to_pose`) |
| `kuka_interfaces` | `MoveToPose.action` |
| `kuka_task` | `pick_cube`: open, approach, close, lift sequence driven by vision; `load_drone`: loads the cube on the landed drone |
| `quadcopter_description` | Quadcopter URDF (velocity controller, downward camera, payload detachable joint), spawn launch |
| `delivery_mission` | Delivery scenario: drone station with a green cross, white landing cross, `drone_mission` node with the markerless cross detector |
| `drone_maps` (not a package) | The saved map of the depot, used by `nav_mode:=map` |
| `drone_navigation` | Drone mapping and navigation: 3D lidar sliced into five flight heights, slam_toolbox, camera-coverage exploration, AMCL on the saved map, Nav2 with the shortest path over all the heights, 3D voxel map ([README](drone_navigation/README.md)) |

Extra dependencies (already in the course Docker image): `ros-humble-ign-ros2-control`, `ros-humble-ros2-controllers`, `ros-humble-kdl-parser`, `ros-humble-realtime-tools`. The drone navigation also needs `ros-humble-navigation2`, `ros-humble-nav2-bringup` and `ros-humble-slam-toolbox`. Gazebo Fortress 6.15 or newer is needed for the detachable-joint attach topic (`ign gazebo --version`).

## Usage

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

## Obstacle course (test)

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
first one is the more exact: 1.1 to 1.5 cm mean error against the true position in three flights,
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
- The **URDF model** for the KUKA robot was taken from the [kuka_robot_descriptions repository](https://github.com/kroshu/kuka_robot_descriptions). Specifically, it is located in `kuka_robot_descriptions/kuka_iontec_support/urdf/`. 
- The **descriptions of Robotiq grippers** were taken from the [PickNik Robotics' GitHub repository](https://github.com/PickNikRobotics/ros2_robotiq_gripper/tree/main).
- [ROS 2](https://index.ros.org/doc/ros2/) for the framework and tools supporting robot development.
- [Gazebo](https://gazebosim.org/docs/latest/getstarted/) for the simulation environment.


Thank you to the original authors for providing these valuable resources.
