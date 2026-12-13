# How to run the KUKA vision-guided pick simulation

This guide is for the arm on its own. For the whole mission with the drone, see the quick start in [README.md](README.md).

These steps were tested on 2026-12-09 (ROS 2 Humble, Gazebo Fortress 6.18) in the empty world (`world:=empty`): all 3 test runs ended with `PICK RESULT: SUCCESS`. In the depot world, the default, the same pick was tested on 2026-12-13 as part of the delivery mission.

All commands below run inside the ROS 2 Humble container, with this repository mounted as `~/ros2_ws/src`.

## 1. Build the workspace

```bash
cd ~/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --cmake-args -DAMENT_CMAKE_SYMLINK_INSTALL=0 --packages-up-to kuka_gazebo kuka_task
source install/setup.bash
```

This builds 7 packages: `kuka_interfaces`, `kuka_description`, `robotiq_description`, `kuka_vision`, `kuka_control`, `kuka_task` and `kuka_gazebo`. The build should finish with no errors and no warnings.

Run `source ~/ros2_ws/install/setup.bash` in every new terminal. 

Optional check of the robot model:

```bash
xacro $(ros2 pkg prefix kuka_description)/share/kuka_description/urdf/kr70_r2100.urdf.xacro \
  gripper_name:=robotiq_2f_85 use_ros2_control:=true controllers_file:=/tmp/x.yaml > /tmp/kuka.urdf
check_urdf /tmp/kuka.urdf
```

## 2. Launch the simulation and the pick (terminal 1)

```bash
ros2 launch kuka_gazebo kuka_bringup.launch.py
```

This single launch file does the following:

1. Starts Gazebo **paused** with the depot world (warehouse, table, overhead RGB-D camera) and spawns the red cube at (0.9, 0.35, 0.02). The first launch downloads the depot model from Gazebo Fuel (see README, "Depot world").
2. Spawns the KUKA KR70 + Robotiq 2F-85 in its home pose and starts `robot_state_publisher`.
3. Starts the bridges for the clock, the RGB-D camera and the gripper attach/detach topics.
4. Starts the vision nodes `cube_detector` and `gripper_detector`.
5. Loads `joint_state_broadcaster`, `arm_controller` (the computed-torque effort controller) and `gripper_controller`.
6. Unpauses Gazebo after `unpause_delay` (4 s). The controllers activate on the first physics step, so the arm never falls under gravity.
7. Starts the `cartesian_planner` action server (`/move_to_pose`).
8. Starts the `pick_cube` node, which runs: home, read the cube from vision, open the gripper, pre-grasp 20 cm above the cube, visual correction, descend, close, attach, lift 25 cm, success check.

**Do not press play in Gazebo yourself.** The launch unpauses it automatically.

On the laptop the simulation runs at about 0.25x real time, so the full pick takes about 2 minutes of wall-clock time. The final log line is:

```
[pick_cube]: PICK RESULT: SUCCESS (cube raised 245 mm, 7 mm from the TCP)
```

### Useful launch arguments

| Argument | Default | Meaning |
|---|---|---|
| `world` | depot | `depot` warehouse or `empty` (table only) |
| `cube_x`, `cube_y`, `cube_z` | 0.9, 0.35, 0.02 | Cube spawn position (world frame) |
| `position_x`, `position_y`, `orientation_yaw` | 0, 0, 0 | Robot spawn pose |
| `run_pick` | true | Set to false to send `/move_to_pose` goals yourself |
| `auto_start` / `unpause_delay` | true / 4.0 | Automatic unpause after the controllers have loaded |
| `time_law` | quintic | `quintic` or `trapezoidal` time law of the Cartesian path |
| `max_linear_speed` | 0.15 | m/s, used when a goal has no duration |
| `visual_correction` | true | Correct the grasp with the camera-measured gripper position |
| `use_detachable_joint` | true | Weld the cube to the gripper after closing the fingers |
| `tcp_offset` | 0.135 | Distance from the gripper base to the finger-pad center [m] |

Example with a different cube position:

```bash
ros2 launch kuka_gazebo kuka_bringup.launch.py cube_x:=0.7 cube_y:=-0.3
```

## Speeding up the pick

The arm moves slowly by default. Two settings control it:

| Setting | Default | Suggested | Effect |
|---|---|---|---|
| `max_linear_speed` (launch argument) | 0.15 m/s | 0.3 to 0.5 m/s | Speed of the long moves (home, pre-grasp) |
| `approach_duration` (`pick_cube` parameter) | 4.0 s | 1.5 s | Duration of the final descent and of the lift |

The computed-torque controller kept tracking errors below 1 mm at 0.15 m/s, so 0.3 to 0.5 m/s should still be accurate. Above that, the KR70 joint speed limits start to matter.

`approach_duration` is not a launch argument. Change it in one of these two ways.

**A. Edit the default** in `kuka_task/kuka_task/pick_cube.py`:

```python
p("approach_duration", 1.5)  # s for the final descent / lift
```

Rebuild with `colcon build --packages-select kuka_task`, then launch as usual:

```bash
ros2 launch kuka_gazebo kuka_bringup.launch.py max_linear_speed:=0.35
```

**B. Run the pick node by hand** with the parameter.

```bash
# terminal 1
ros2 launch kuka_gazebo kuka_bringup.launch.py run_pick:=false max_linear_speed:=0.35
# terminal 2, once the arm is holding still
ros2 run kuka_task pick_cube --ros-args -p use_sim_time:=true -p approach_duration:=1.5
```

The node's default topic names match the single-robot launch, so it needs no other parameters.

Note: the wall-clock time also depends on how fast Gazebo runs on your machine. With the default settings (2 ms physics step, 1280x960 RGB-D camera at 10 Hz, shadows off) the laptop runs at about 0.9x real time. The whole pick takes about 23 s from `ros2 launch` to `PICK RESULT`, and about 17 s after the unpause.

## 3. Check that everything works (terminal 2)

```bash
ros2 control list_controllers
# joint_state_broadcaster  active
# arm_controller           kuka_control/ComputedTorqueController  active
# gripper_controller       position_controllers/GripperActionController  active

ros2 topic echo --once /cube/position        # vision: about (0.903, 0.350, 0.022), true value (0.90, 0.35, 0.02)
ros2 topic echo --once /gripper/position     # vision: point between the fingers
ros2 topic echo --once /cartesian_planner/tcp_pose   # kinematic TCP, for comparison
```

Watch the pick progress in the terminal 1 log, or filter it:

```bash
ros2 launch kuka_gazebo kuka_bringup.launch.py 2>&1 | tee /tmp/bringup.log
grep -E "PICK RESULT|Move finished|Cube \(vision|Gripper vision|aborted|ERROR" /tmp/bringup.log
```

Expected while the pick runs: every `Move finished: reached` line has a position error below 1 mm. `Gripper vision ... xy bias` is about 3.5 mm at pre-grasp.

## 4. Visualize and collect results for the report

```bash
# Annotated camera image of the cube detection
ros2 run rqt_image_view rqt_image_view /cube/debug_image

# Joint tracking errors and torques of the computed-torque controller
ros2 run plotjuggler plotjuggler
#   /arm_controller/state/error/positions[0..5]   joint position errors
#   /arm_controller/state/actual/effort[0..5]     applied torques
#   /cartesian_planner/tcp_pose                   TCP trajectory

# Planned Cartesian path in RViz: add a Path display on /cartesian_planner/planned_path (fixed frame: world)
rviz2
```

To command the arm by hand, launch with `run_pick:=false` and send a goal:

```bash
ros2 action send_goal /move_to_pose kuka_interfaces/action/MoveToPose \
  "{target: {header: {frame_id: base_link}, pose: {position: {x: 1.0, y: 0.2, z: 0.4}, orientation: {x: 0.7071, y: 0.7071, z: 0.0, w: 0.0}}}, duration: 0.0}" --feedback

ros2 action send_goal /gripper_controller/gripper_cmd control_msgs/action/GripperCommand \
  "{command: {position: 0.43, max_effort: 30.0}}"     # 0.0 = open
```

## 5. Stop

Press `Ctrl+C` in terminal 1. If a Gazebo process is left over, run `pkill -f "ign gazebo"`.

## Troubleshooting

| Symptom | Fix |
|---|---|
| Launch hangs at start, or no warehouse | The depot model is being downloaded from Fuel (first launch) or there is no internet; `world:=empty` runs without it |
| Gazebo window does not open | Run `xhost +local:` on the host, then check `echo $DISPLAY` inside the container |
| Spawner times out / controllers not active | Increase `unpause_delay` (e.g. `unpause_delay:=15.0`) on a slow machine |
| Arm drops at start | Gazebo was unpaused by hand before the controllers loaded; restart and let `auto_start` unpause it |
| The mission stays in WAIT, `Could not contact service /controller_manager/list_controllers` | Gazebo froze at start-up: the reply with the robot description got lost and the controller plugin waits for it forever. It happens now and then; stop the launch (`Ctrl+C`) and start it again |
| Build fails with `failed to create symbolic link ... Is a directory` | The workspace was first built without `--symlink-install`. Build without it: `colcon build --cmake-args -DAMENT_CMAKE_SYMLINK_INSTALL=0` |
| `/cube/position` silent | Check that the camera topics arrive: `ros2 topic hz /overhead_camera/image` |
| Pick log says "Visual bias above max_visual_correction" | The gripper detector is off by more than 3 cm, so the correction is skipped and the pick uses the vision cube position only |
| Packages not found after the build | `source ~/ros2_ws/install/setup.bash` in that terminal |

## Known limitations (worth stating in the report)

- The cube detector pairs each colour image with the depth image of the same time (the last 10 of both are kept, since some are lost when the simulation is slow) and ignores colour images without one, and red objects outside the arm's workspace (bricks, barrels). The pick waits up to 20 s for the cube position after the lift.
- The lift is held by the detachable joint (Gazebo `DetachableJoint` system). The fingers close to 0.43 rad and touch the cube but do not squeeze it.
- In simulation the robot kinematics are exact, so the visual correction cannot improve on them. It can only add the gripper detector's own error, about 3 mm.
- When the gripper is closed, the `/gripper/position` z estimate is about 12 mm low, because its offset was calibrated with the gripper open.
- The multi-robot launch (`multi_kuka_bringup.launch.py`) spawns robots without controllers.
