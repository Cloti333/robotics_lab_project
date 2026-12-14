# A drone and a KUKA arm deliver a package

ROS 2 Humble and Gazebo Fortress. A **quadcopter** flies to a **KUKA arm** through two walls, each
with one opening at a different height. The arm puts a red cube in its tray, and the drone brings it
home. On the first flight the drone has no map: it explores and builds one.

- **Localization**: IMU and 3D lidar in a Kalman filter, plus slam_toolbox (AMCL on a saved map)
- **Navigation**: Nav2 with one map per flight height
- **Control**: own flight controller for the drone, own computed-torque controller for the arm
- **Vision**: crosses, cube and gripper found by colour and shape, without markers
- **Cooperation**: the drone tells the arm where its tray is; a load cell confirms the cube

On this course the drone uses only its simulated sensors; its true position only serves to measure the
errors. Still simplified: the cube is held by a fixed joint, not by friction, and the sensors are
cleaner than real ones.

## Run it from scratch

You need Linux with a desktop, git, [Docker](https://docs.docker.com/engine/install/) and about 10 GB of disk.

**On your computer.** Clone into your home folder: the run script looks for the project there.

```bash
cd ~
git clone https://github.com/Cloti333/robotics_lab_project.git
cd robotics_lab_project
./scripts/fetch_depot_model.sh    # warehouse model, 82 MB

cd docker
./docker_build_image.sh rl_image                                   # downloads several GB
./docker_run_container.sh rl_image rl_cont robotics_lab_project    # image, container, folder
```

Another terminal in the same container: `./docker_connect.sh rl_cont`. The container is deleted when you
leave its first terminal: your files and maps stay in the project folder, but build the workspace again
next time.

**In the container**

```bash
cd ~/ros2_ws
colcon build --cmake-args -DAMENT_CMAKE_SYMLINK_INSTALL=0
source install/setup.bash

# First flight: explore and save the map (over the one of the flight before)
ros2 launch delivery_mission obstacle_course.launch.py rviz:=true

# Next flights: use the saved map
ros2 launch delivery_mission obstacle_course.launch.py nav_mode:=map rviz:=true

# Simpler mission: warehouse without walls, map included, Gazebo's exact position
ros2 launch delivery_mission delivery.launch.py nav_mode:=map
```

The log ends with `HOME: landed on the green cross` and the measured errors; close with `Ctrl+C`.
In RViz the orange trail is the position from IMU and lidar alone, the cyan one the position in the
map. `gui:=false` runs without the Gazebo window, and faster.

| Problem | Solution |
|---|---|
| "Another Gazebo simulation is still running" | Close it, or `pkill -9 -f "ign gazebo"` in the container |
| No take-off after a minute | Gazebo froze at start-up: `Ctrl+C` and launch again |
| No window opens | `xhost +local:` on your computer |
| Very slow | Plug in the charger |

## Results

One flight each on the course with the walls (simulated time):

| | Exploring | Saved map |
|---|---|---|
| Time, distance | 183 s, 91 m | 123 s, 61 m |
| Landing error, white / green cross | 12 / 6 mm | 4 / 8 mm |
| Smallest distance from an obstacle | 38 cm | 23 cm |

## Packages

| Package | Contents |
|---|---|
| `delivery_mission` | The missions and their launch files, landing crosses, scale |
| `drone_navigation` | Drone localization, mapping, planning over the heights, referee |
| `drone_control` | Drone flight controller |
| `quadcopter_description` | Drone model and sensors |
| `kuka_description`, `robotiq_description` | Arm and gripper models |
| `kuka_control`, `kuka_interfaces` | Arm controller, Cartesian planner and its action |
| `kuka_vision`, `kuka_task` | Cube and gripper detection, pick and loading sequences |
| `kuka_gazebo` | Worlds and simulation start-up |

## More details

- [The course with the walls](docs/obstacle_course.md): how the drone flies it, errors, options
- [Drone and delivery mission](quadcopter_description/README.md), [navigation and maps](drone_navigation/README.md)
- [The arm](docs/arm.md): vision, control, planning, launch options; [arm step by step](RUN_SIMULATION.md)

## License
This project is licensed under the Apache 2.0 License. See the [LICENSE](./LICENSE) file for details.

## Acknowledgements

Started from [KUKA-ROS2](https://github.com/REZ3LIET/KUKA-ROS2). KUKA model from
[kuka_robot_descriptions](https://github.com/kroshu/kuka_robot_descriptions), grippers from
[ros2_robotiq_gripper](https://github.com/PickNikRobotics/ros2_robotiq_gripper), warehouse from
[Open Robotics](kuka_gazebo/models/depot/ATTRIBUTION.md) (CC BY 4.0), Docker scripts from the
[Robotics Lab course](https://github.com/RoboticsLab2026/ros2_docker_scripts). Thank you to the authors.
