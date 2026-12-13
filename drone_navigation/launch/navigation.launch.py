"""Mapping, localization and Nav2 for the quadcopter (include it after the drone spawn).

nav_mode:=explore  (first mission, unknown depot)
    slam_toolbox (online async) on /quadcopter/scan -> map, map -> quadcopter/odom
    coverage_explorer (camera-coverage exploration, /explore/resume)
nav_mode:=map      (later missions, saved map in map_dir)
    map_server (map_dir/slam_map.yaml) + AMCL (omni motion model), initial pose =
    the drone start (start_x, start_y, start_yaw)
Always:
    odom_tf        quadcopter/odom -> base_footprint -> base_link
    cloud_slicer   lidar -> /quadcopter/scan (SLAM band), /quadcopter/nav_scan (active layer)
    layer_mapper   2D maps per flight layer, 3D voxel map, /nav_map; loads them in map mode
    height_planner a second Nav2 planner_server: path length at every flight height
    Nav2           nav2_bringup/navigation_launch.py with config/nav2_params.yaml
    static TF      world -> map (identity: the odometry is the world frame)
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from drone_navigation.common import saved_layer_heights
from launch_ros.actions import Node
from nav2_common.launch import RewrittenYaml


def setup(context, *args, **kwargs):
    lc = lambda name: LaunchConfiguration(name).perform(context)  # noqa: E731
    share = get_package_share_directory('drone_navigation')
    mode = lc('nav_mode')
    map_dir = os.path.expanduser(lc('map_dir'))
    nav2_params = lc('nav2_params') or os.path.join(share, 'config', 'nav2_params.yaml')
    heights = [float(v) for v in lc('layer_heights').replace(',', ' ').split()]
    if mode == 'map':  # a saved map can only be flown at the heights it was recorded for
        heights = saved_layer_heights(map_dir) or heights
    band_half = float(lc('band_half'))
    sim = {'use_sim_time': True}
    layers = {'layer_heights': heights, 'band_half': band_half}

    actions = [
        Node(package='tf2_ros', executable='static_transform_publisher', name='world_to_map',
             arguments=['--frame-id', 'world', '--child-frame-id', 'map'], parameters=[sim]),
        Node(package='drone_navigation', executable='odom_tf', parameters=[sim], output='screen'),
        Node(package='drone_navigation', executable='cloud_slicer',
             parameters=[sim, {'slam_min_z': heights[0] - band_half,
                               'slam_max_z': heights[0] + band_half,
                               'band_half': band_half, 'initial_layer_z': heights[0]}],
             output='screen'),
        Node(package='drone_navigation', executable='layer_mapper',
             parameters=[sim, layers, {'map_dir': map_dir, 'load': mode == 'map',
                                       'initial_layer_z': heights[0]}],
             output='screen'),
    ]

    if mode == 'explore':
        actions += [
            Node(package='slam_toolbox', executable='async_slam_toolbox_node', name='slam_toolbox',
                 parameters=[os.path.join(share, 'config', 'slam_toolbox.yaml'), sim],
                 output='screen'),
            Node(package='drone_navigation', executable='coverage_explorer',
                 parameters=[sim, {'seen_radius': float(lc('seen_radius'))}], output='screen'),
        ]
    else:
        map_yaml = os.path.join(map_dir, 'slam_map.yaml')
        actions += [
            Node(package='nav2_map_server', executable='map_server', name='map_server',
                 parameters=[nav2_params, sim, {'yaml_filename': map_yaml}], output='screen'),
            Node(package='nav2_amcl', executable='amcl', name='amcl',
                 parameters=[nav2_params, sim, {
                     'initial_pose.x': float(lc('start_x')),
                     'initial_pose.y': float(lc('start_y')),
                     'initial_pose.yaw': float(lc('start_yaw'))}],
                 output='screen'),
            Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                 name='lifecycle_manager_localization',
                 parameters=[sim, {'autostart': True, 'node_names': ['map_server', 'amcl']}],
                 output='screen'),
        ]

    # Second planner, to compare the flight heights before a leg (see height_planner.yaml)
    actions += [
        Node(package='nav2_planner', executable='planner_server', name='planner_server',
             namespace='height_planner', output='screen',
             parameters=[os.path.join(share, 'config', 'height_planner.yaml')]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager', namespace='height_planner', output='screen',
             parameters=[sim, {'autostart': True, 'node_names': ['planner_server']}]),
    ]

    actions.append(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('nav2_bringup'), 'launch', 'navigation_launch.py')),
        launch_arguments={'use_sim_time': 'true', 'autostart': 'true',
                          'params_file': RewrittenYaml(
                              source_file=nav2_params, root_key='', convert_types=True,
                              param_rewrites={'default_nav_to_pose_bt_xml': os.path.join(
                                  share, 'config', 'navigate_to_pose_drone.xml')})}.items()))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('nav_mode', default_value='explore', choices=['explore', 'map']),
        DeclareLaunchArgument('map_dir', default_value='~/ros2_ws/src/drone_maps',
                              description='Where the maps and the mission memory are saved'),
        DeclareLaunchArgument('nav2_params', default_value='',
                              description='Nav2 params (default: config/nav2_params.yaml)'),
        DeclareLaunchArgument('layer_heights', default_value='0.9 1.4 1.9 2.4 2.9',
                              description='World z of the flight layers (tables at 0, floor -0.8)'),
        DeclareLaunchArgument('band_half', default_value='0.5',
                              description='Each layer map holds the points within +- this'),
        DeclareLaunchArgument('seen_radius', default_value='1.2',
                              description='Camera footprint radius used by the explorer [m]'),
        DeclareLaunchArgument('start_x', default_value='20.5',
                              description='Map mode: AMCL initial pose = drone start'),
        DeclareLaunchArgument('start_y', default_value='1.3'),
        DeclareLaunchArgument('start_yaw', default_value='3.1416'),
        OpaqueFunction(function=setup),
    ])
