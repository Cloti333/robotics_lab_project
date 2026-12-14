# The arm on its own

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

    Modify `robot_list` in [multi_kuka_bringup.launch.py](../kuka_gazebo/launch/multi_kuka_bringup.launch.py) and run `ros2 launch kuka_gazebo multi_kuka_bringup.launch.py`. These robots are spawned without controllers.

## Depot world

`kuka_gazebo/world/depot_world.sdf` puts the KUKA cell (table, arm, overhead camera) in the empty half of the OpenRobotics **Depot** warehouse, taken from the `husky_depot` world. The floor is at z = -0.8, so the tabletop stays at z = 0 and none of the arm's coordinates changed. The depot is shifted by +9 m in x: depot-frame (x, y) = world (x - 9, y). Its simplified collision boxes (walls, box stacks, pillars, shelf posts) come with it. The Husky of the original world is not included.

The depot model (Open Robotics, CC BY 4.0, 101 MB) is not in the repository. Run `scripts/fetch_depot_model.sh` once and build again: it saves the model in `kuka_gazebo/models/depot`, and Gazebo needs no internet. Without it everything still works, but Gazebo downloads 82 MB in every new container, and its window does not respond until it is done.
