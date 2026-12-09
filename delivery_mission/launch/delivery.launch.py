"""Delivery scenario: the quadcopter lands on the ArUco pad, then the KUKA loads the cube on it.

  * kuka_gazebo/kuka_bringup: world (paused), red cube, KUKA + gripper, vision,
    controllers, Cartesian planner (its own pick node is switched off)
  * ArUco landing pad on the table in front of the arm (pad_x, pad_y)
  * quadcopter on the floor next to the table (drone_x, drone_y), spawned while the
    world is still paused so its payload joint can be released before physics starts
  * drone_mission: take-off, flight to the pad, camera-based centring, landing,
    arrival report on /quadcopter/mission_state + /quadcopter/tray_pose
  * load_drone: waits for the arrival, picks the cube with vision and places it on
    the drone's tray, then welds it to the drone

Result lines to look for:
  [drone_mission]: LANDED on the marker (...)
  [load_drone]: DELIVERY LOADING RESULT: SUCCESS (...)
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable,
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    mission_share = get_package_share_directory('delivery_mission')
    models = os.path.join(mission_share, 'models')
    lc = LaunchConfiguration

    # Both launch files declare arguments with the same names (robot_name, namespace,
    # ...): the drone include runs in its own scope so they don't leak into each other.
    # (kuka_bringup must stay unscoped: its event handlers read its arguments later.)
    kuka = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('kuka_gazebo'), 'launch', 'kuka_bringup.launch.py')),
        launch_arguments={
            'run_pick': 'false',
            'gui': lc('gui'),
            'cube_x': lc('cube_x'),
            'cube_y': lc('cube_y'),
            # leaves time to spawn the pad and the drone (and release its payload
            # joint) before physics starts
            'unpause_delay': lc('unpause_delay'),
        }.items())

    spawn_pad = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-file', os.path.join(models, 'aruco_marker', 'model.sdf'),
                   '-name', 'aruco_marker',
                   '-x', lc('pad_x'), '-y', lc('pad_y'), '-z', '0.0'],
        output='both')

    drone = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('quadcopter_description'), 'launch',
            'spawn_quadcopter.launch.py')),
        launch_arguments={
            'x': lc('drone_x'),
            'y': lc('drone_y'),
            'z': lc('drone_z'),
            'yaw': lc('drone_yaw'),
            'robot_name': 'quadcopter',
            'namespace': 'quadcopter',
            'start_gazebo': 'false',
            'payload_model': 'red_cube',
            'payload_link': 'cube_link',
        }.items())

    drone_mission = Node(
        package='delivery_mission',
        executable='drone_mission',
        parameters=[{
            'use_sim_time': True,
            'pad_x': ParameterValue(lc('pad_x'), value_type=float),
            'pad_y': ParameterValue(lc('pad_y'), value_type=float),
            'cruise_height': ParameterValue(lc('cruise_height'), value_type=float),
        }],
        output='screen')

    load_drone = Node(
        package='kuka_task',
        executable='load_drone',
        name='load_drone',
        parameters=[{
            'use_sim_time': True,
            'move_action': '/move_to_pose',
            'gripper_action': '/gripper_controller/gripper_cmd',
            'tcp_topic': '/cartesian_planner/tcp_pose',
            'attach_topic': '/gripper/attach',
            'detach_topic': '/gripper/detach',
            'attach_state_topic': '/gripper/attach_state',
            'robot_x': 0.0,
            'robot_y': 0.0,
            'robot_yaw': 0.0,
            'visual_correction': True,
            'use_detachable_joint': True,
            'approach_duration': 1.0,
        }],
        output='screen')

    return LaunchDescription([
        DeclareLaunchArgument('pad_x', default_value='1.3',
                              description='ArUco landing pad, in front of the arm [m]'),
        DeclareLaunchArgument('pad_y', default_value='0.0'),
        DeclareLaunchArgument('cube_x', default_value='0.9',
                              description='Red cube, to the side of the pad [m]'),
        DeclareLaunchArgument('cube_y', default_value='0.35'),
        DeclareLaunchArgument('drone_x', default_value='2.4',
                              description='Drone start on the floor, off the table [m]'),
        DeclareLaunchArgument('drone_y', default_value='-1.6'),
        DeclareLaunchArgument('drone_z', default_value='-0.73',
                              description='Floor is at z = -0.8; feet 52 mm below base_link'),
        DeclareLaunchArgument('drone_yaw', default_value='0.0'),
        DeclareLaunchArgument('cruise_height', default_value='0.9',
                              description='Flight height above the table [m]'),
        DeclareLaunchArgument('unpause_delay', default_value='8.0'),
        DeclareLaunchArgument('gui', default_value='true',
                              description='Open the Gazebo window'),
        AppendEnvironmentVariable('IGN_GAZEBO_RESOURCE_PATH', models),
        kuka,
        spawn_pad,
        GroupAction([drone], scoped=True),
        drone_mission,
        load_drone,
    ])
