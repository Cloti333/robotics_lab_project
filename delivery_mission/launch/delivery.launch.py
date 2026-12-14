"""Delivery scenario: the quadcopter flies across the depot, lands on the white cross on
the KUKA table, then the KUKA loads the cube on it.

  * kuka_gazebo/kuka_bringup: depot world (paused), red cube, KUKA + gripper, vision,
    controllers, Cartesian planner (its own pick node is switched off)
  * white landing cross painted on the table in front of the arm (pad_x, pad_y)
  * drone station: a second table with a green cross, elsewhere in the depot
    (drone_x, drone_y); the quadcopter is spawned on its green cross while the world
    is still paused, so its payload joint can be released before physics starts
  * drone_mission (nav_mode):
      route    take-off, fixed waypoints, markerless detection of the white cross,
               camera-based centring, landing
      explore  drone_navigation (lidar, slam_toolbox, layered maps, Nav2, coverage
               explorer): explore until the camera sees the white cross, land, wait
               for the cube, fly home to the green cross, save maps + cross positions
      map      same flight on the saved map, with AMCL, straight to the saved cross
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
    LogInfo,
    OpaqueFunction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def use_saved_heights(context, *args, **kwargs):
    """nav_mode:=map: a saved map can only be flown at the heights it was recorded for."""
    conf = context.launch_configurations
    if conf['nav_mode'] != 'map':
        return []
    from drone_navigation.common import saved_layer_heights
    saved = saved_layer_heights(conf['map_dir'])
    if saved is None:
        return [LogInfo(msg='No saved layer maps in ' + conf['map_dir']
                        + ': run nav_mode:=explore first')]
    text = ' '.join(str(z) for z in saved)
    if text == conf['layer_heights']:
        return []
    conf['layer_heights'] = text
    return [LogInfo(msg='Flight heights of the saved map: ' + text
                    + ' (run nav_mode:=explore to record other heights)')]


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
            'world': lc('world'),
            'gui': lc('gui'),
            'cube_x': lc('cube_x'),
            'cube_y': lc('cube_y'),
            # leaves time to spawn the cross, the station and the drone (and release
            # its payload joint) before physics starts
            'unpause_delay': lc('unpause_delay'),
        }.items())

    spawn_cross = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-file', os.path.join(models, 'white_cross', 'model.sdf'),
                   '-name', 'white_cross',
                   '-x', lc('pad_x'), '-y', lc('pad_y'), '-z', '0.0'],
        output='both')

    # Start table with the green cross; the drone is spawned on its centre.
    spawn_station = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-file', os.path.join(models, 'drone_station', 'model.sdf'),
                   '-name', 'drone_station',
                   '-x', lc('drone_x'), '-y', lc('drone_y'), '-z', lc('station_z')],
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

    use_nav = IfCondition(PythonExpression(["'", lc('nav_mode'), "' != 'route'"]))
    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('drone_navigation'), 'launch', 'navigation.launch.py')),
        launch_arguments={
            'nav_mode': lc('nav_mode'),
            'map_dir': lc('map_dir'),
            'layer_heights': lc('layer_heights'),
            'start_x': lc('drone_x'),
            'start_y': lc('drone_y'),
            'start_yaw': lc('drone_yaw'),
        }.items(),
        condition=use_nav)

    drone_mission = Node(
        package='delivery_mission',
        executable='drone_mission',
        parameters=[{
            'use_sim_time': True,
            'nav_mode': lc('nav_mode'),
            'map_dir': lc('map_dir'),
            'layer_heights': ParameterValue(lc('layer_heights'), value_type=str),
            'explore_layer': ParameterValue(lc('explore_layer'), value_type=int),
            'pad_x': ParameterValue(lc('pad_x'), value_type=float),
            'pad_y': ParameterValue(lc('pad_y'), value_type=float),
            'cruise_height': ParameterValue(lc('cruise_height'), value_type=float),
            'approach_height': ParameterValue(lc('approach_height'), value_type=float),
            'waypoints': ParameterValue(lc('waypoints'), value_type=str),
            'transit_speed': ParameterValue(lc('transit_speed'), value_type=float),
        }],
        output='screen')

    payload_scale = Node(
        package='delivery_mission',
        executable='payload_scale',
        parameters=[{'use_sim_time': True}],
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
            # the exploration can take a while before the drone lands
            'drone_timeout': 3600.0,
        }],
        output='screen')

    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='depot', choices=['depot', 'empty'],
                              description='kuka_gazebo world: depot warehouse or empty'),
        DeclareLaunchArgument('nav_mode', default_value='explore',
                              choices=['route', 'explore', 'map'],
                              description='route: fixed waypoints; explore: SLAM + exploration '
                                          '(first mission); map: saved map + AMCL'),
        DeclareLaunchArgument('map_dir', default_value='~/ros2_ws/src/drone_maps',
                              description='Saved maps and cross positions (explore writes, map reads)'),
        DeclareLaunchArgument('layer_heights', default_value='0.9 1.4 1.9 2.4 2.9',
                              description='World z of the flight layers [m]; with nav_mode:=map '
                                          'the heights of the saved map are used'),
        DeclareLaunchArgument('explore_layer', default_value='-1',
                              description='Layer index flown while exploring (-1: the highest)'),
        DeclareLaunchArgument('pad_x', default_value='1.3',
                              description='White landing cross, in front of the arm [m]'),
        DeclareLaunchArgument('pad_y', default_value='0.0'),
        DeclareLaunchArgument('cube_x', default_value='0.9',
                              description='Red cube, to the side of the pad [m]'),
        DeclareLaunchArgument('cube_y', default_value='0.35'),
        DeclareLaunchArgument('drone_x', default_value='20.5',
                              description='Drone station (green cross), past the depot racks [m]'),
        DeclareLaunchArgument('drone_y', default_value='1.3'),
        DeclareLaunchArgument('station_z', default_value='0.0',
                              description='Station tabletop height (floor is at z = -0.8) [m]'),
        DeclareLaunchArgument('drone_z', default_value='0.06',
                              description='Drone spawn height: tabletop + 52 mm feet + margin'),
        DeclareLaunchArgument('drone_yaw', default_value='3.1416',
                              description='Facing the KUKA'),
        DeclareLaunchArgument('cruise_height', default_value='3.0',
                              description='Take-off height above the tables, over the racks [m]'),
        DeclareLaunchArgument('waypoints', default_value='2.4,-1.6,3.0; 2.4,-1.6,0.9',
                              description='Route "x,y,z; ..." (world) after the take-off: '
                                          'cross the depot high, then come down beside the '
                                          'KUKA cell, away from the arm'),
        DeclareLaunchArgument('approach_height', default_value='0.9',
                              description='Height of the last leg to the white cross [m]'),
        DeclareLaunchArgument('transit_speed', default_value='1.5',
                              description='Max horizontal speed along the route [m/s]'),
        DeclareLaunchArgument('unpause_delay', default_value='8.0'),
        DeclareLaunchArgument('gui', default_value='true',
                              description='Open the Gazebo window'),
        OpaqueFunction(function=use_saved_heights),
        AppendEnvironmentVariable('IGN_GAZEBO_RESOURCE_PATH', models),
        kuka,
        spawn_cross,
        spawn_station,
        GroupAction([drone], scoped=True),
        navigation,
        payload_scale,
        drone_mission,
        load_drone,
    ])
