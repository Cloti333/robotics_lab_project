"""Obstacle course: the delivery through two walls that only a climbing drone can cross.

The KUKA cell of the depot, the drone's station at the other end, and in between two walls
of boxes with one opening each: one high, one lower. See course_mission for how
the drone finds its way, and `ros2 run drone_navigation course_check` for the proof that a
ground robot, or a drone at one constant height, cannot do it.

  ros2 launch delivery_mission obstacle_course.launch.py                  first flight, no map
  ros2 launch delivery_mission obstacle_course.launch.py nav_mode:=map    on the map of the first

World frame: tabletops at z = 0, floor at z = -0.8. Map frame: the drone's start, z from the floor.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable, DeclareLaunchArgument, GroupAction, IncludeLaunchDescription,
    OpaqueFunction, SetEnvironmentVariable, TimerAction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from nav2_common.launch import RewrittenYaml

from delivery_mission import shared_memory

PAD = (1.3, 0.0)  # white cross, world
FLOOR = -0.8
TRUTH = '/referee/ground_truth'
RADIUS = '0.5'  # the propeller tips are at 0.40 m: 10 cm more than in the open depot


def include(package, name, arguments):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory(package), 'launch', name)),
        launch_arguments=arguments.items())


def clean_shared_memory():
    removed, free, total = shared_memory.clean()
    print(f'[obstacle_course] shared memory: {removed} old files removed, '
          f'{free / 1e6:.0f} of {total / 1e6:.0f} MB free')
    if free < 25e6:
        print('[obstacle_course] WARNING: too little shared memory, images will be lost: close '
              'other ROS programs, or start the container with --ipc=host')


def setup(context, *args, **kwargs):
    clean_shared_memory()
    lc = lambda name: LaunchConfiguration(name).perform(context)  # noqa: E731
    num = lambda name: float(lc(name))  # noqa: E731
    nav = get_package_share_directory('drone_navigation')
    models = os.path.join(get_package_share_directory('delivery_mission'), 'models')
    sim = {'use_sim_time': True}
    mode = lc('nav_mode')
    map_dir = os.path.expanduser(lc('map_dir'))
    heights = [float(v) for v in lc('layer_heights').replace(',', ' ').split()]
    band = {'band_half': num('band_half')}
    start = [num('drone_x'), num('drone_y'), 3.1416]
    goal = [float(v) for v in lc('goal').replace(',', ' ').split()]
    nav2_params = os.path.join(nav, 'config', 'nav2_params.yaml')
    # Mapping needs the points, flying on a finished map does not
    lidar_rate = lc('lidar_rate') or ('10' if mode == 'explore' else '5')
    lifecycle = {'autostart': True, 'node_names': ['planner_server']}

    def spawn(model, x, y):
        return Node(package='ros_gz_sim', executable='create', output='both', arguments=[
            '-file', os.path.join(models, model, 'model.sdf'), '-name', model,
            '-x', str(x), '-y', str(y), '-z', '0.0'])

    if mode == 'explore':
        localization = [Node(
            package='slam_toolbox', executable='async_slam_toolbox_node', name='slam_toolbox',
            # Inside an opening the lidar sees little more than its sides, and a scan matched
            # 0.3 m off. The drift between two scans is below 1 cm: search +-0.1 m, not 0.25.
            parameters=[os.path.join(nav, 'config', 'slam_toolbox.yaml'), sim,
                        # And the walls look alike: with the default +-4 m a loop closure
                        # once moved the drone 1.4 m. The real drift stays below 0.35 m.
                        {'correlation_search_space_dimension': 0.2,
                         'loop_search_space_dimension': 1.5}], output='screen')]
    else:
        localization = [
            Node(package='nav2_map_server', executable='map_server', name='map_server',
                 parameters=[nav2_params, sim, {
                     'yaml_filename': os.path.join(map_dir, 'slam_map.yaml')}], output='screen'),
            Node(package='nav2_amcl', executable='amcl', name='amcl',  # starts at (0, 0, 0)
                 parameters=[nav2_params, sim], output='screen'),
            TimerAction(period=4.0, actions=[Node(
                package='nav2_lifecycle_manager', executable='lifecycle_manager',
                name='lifecycle_manager_localization', output='screen',
                parameters=[sim, {'autostart': True, 'node_names': ['map_server', 'amcl']}])])]

    # What the three lifecycle managers start (the last list is in Nav2's navigation_launch.py)
    managed = ['/height_planner/planner_server',
               '/controller_server /smoother_server /planner_server /behavior_server '
               '/bt_navigator /waypoint_follower /velocity_smoother']
    if mode == 'map':
        managed.append('/map_server /amcl')

    return [
        AppendEnvironmentVariable('IGN_GAZEBO_RESOURCE_PATH', models),
        # (not scoped: its event handlers read its arguments later, see delivery.launch.py)
        include('kuka_gazebo', 'kuka_bringup.launch.py', {
            'run_pick': 'false', 'world': 'obstacle', 'gui': lc('gui'), 'unpause_delay': '8.0',
            'max_linear_speed': lc('arm_speed'), 'max_angular_speed': '2.0',
            'camera_enable_topic': '/overhead_camera/enable'}),
        spawn('white_cross', *PAD),
        spawn('drone_station', start[0], start[1]),
        GroupAction([include('quadcopter_description', 'spawn_quadcopter.launch.py', {
            'x': str(start[0]), 'y': str(start[1]), 'z': '0.06', 'yaw': str(start[2]),
            'robot_name': 'quadcopter', 'namespace': 'quadcopter', 'start_gazebo': 'false',
            'world': 'depot',  # not used: else it inherits 'obstacle', which it does not know
            'payload_model': 'red_cube', 'payload_link': 'cube_link',
            'lidar_rate': lidar_rate, 'lidar_noise': '0.01',
            # Gazebo's true pose: only for the referee, no node of the drone reads it
            'truth_topic': TRUTH, 'own_controller': lc('own_controller')})], scoped=True),
        Node(package='drone_control', executable='flight_controller', output='screen',
             parameters=[sim], condition=IfCondition(lc('own_controller'))),
        Node(package='kuka_task', executable='load_drone', name='load_drone', output='screen',
             parameters=[sim, {
                 'move_action': '/move_to_pose', 'gripper_action': '/gripper_controller/gripper_cmd',
                 'tcp_topic': '/cartesian_planner/tcp_pose', 'attach_topic': '/gripper/attach',
                 'detach_topic': '/gripper/detach', 'attach_state_topic': '/gripper/attach_state',
                 'robot_x': 0.0, 'robot_y': 0.0, 'robot_yaw': 0.0, 'visual_correction': True,
                 'use_detachable_joint': True, 'approach_duration': 0.8, 'drone_timeout': 3600.0,
                 'camera_enable_topic': '/overhead_camera/enable', 'vision_window': 0.3,
                 'vision_timeout': 8.0, 'pick_attempts': 3}]),

        # Gazebo renders every sensor fast only while its users ask for it
        Node(package='kuka_control', executable='sensor_throttle', output='screen', parameters=[{
            'enable_topics': ['/quadcopter/lidar/enable', '/quadcopter/camera/enable',
                              '/overhead_camera/enable'],
            'sensors': ['/quadcopter/lidar', '/quadcopter/camera/image', '/overhead_camera'],
            'rates': [float(lidar_rate), 10.0, 5.0], 'idle_rate': num('idle_rate')}]),

        # --- what the drone has: lidar height, SLAM, layer maps, Nav2 ---
        # Later: when these thirty nodes start together with Gazebo, the arm's plugin may miss the
        # answer with its robot description, and the simulation hangs. The world is still paused.
        TimerAction(period=num('nav_delay'), actions=[
            Node(package='drone_navigation', executable='inertial_odom', output='screen',
                 parameters=[sim]),
            Node(package='drone_navigation', executable='cloud_slicer', output='screen',
                 parameters=[sim, band, {'slam_min_z': 1.1, 'slam_max_z': 2.1,
                                         'initial_layer_z': heights[0]}]),
            Node(package='drone_navigation', executable='layer_mapper', output='screen',
                 parameters=[sim, band, {
                     'layer_heights': heights, 'initial_layer_z': heights[0], 'map_dir': map_dir,
                     'load': mode == 'map', 'update': mode == 'explore',
                     # the inside of the depot: the drone never plans outside it
                     'origin_x': start[0] - 24.4, 'origin_y': start[1] - 8.0, 'width': 31.0,
                     'height': 16.0, 'voxel_min_z': 0.15, 'voxel_max_z': 8.0, 'free_range': 14.0}]),
            *localization,
            Node(package='nav2_planner', executable='planner_server', name='planner_server',
                 namespace='height_planner', output='screen',
                 parameters=[RewrittenYaml(
                     source_file=os.path.join(nav, 'config', 'height_planner.yaml'), root_key='',
                     convert_types=True, param_rewrites={'robot_radius': RADIUS})]),
            # A little later: started together, the two may miss each other's first answer
            TimerAction(period=4.0, actions=[
                Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                     name='lifecycle_manager', namespace='height_planner', output='screen',
                     parameters=[sim, lifecycle])]),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(
                    get_package_share_directory('nav2_bringup'), 'launch', 'navigation_launch.py')),
                # namespace: else it inherits the drone's, from the spawn launch above
                launch_arguments={'namespace': '', 'use_sim_time': 'true', 'autostart': 'true',
                                  'params_file': RewrittenYaml(
                                      source_file=nav2_params, root_key='', convert_types=True,
                                      param_rewrites={
                                          'robot_radius': RADIUS,
                                          'odom_topic': '/quadcopter/odom_est',
                                          **{k: lc('drone_speed') for k in (
                                              'max_vel_x', 'max_vel_y', 'max_speed_xy')},
                                          'min_vel_x': '-' + lc('drone_speed'),
                                          'min_vel_y': '-' + lc('drone_speed'),
                                          # With 2 s the faster moves end beyond the map around
                                          # the drone (+-3 m), and the controller drops them
                                          'sim_time': lc('look_ahead'),
                                          **{k: '1.5' for k in ('acc_lim_x', 'acc_lim_y')},
                                          **{k: '-1.5' for k in ('decel_lim_x', 'decel_lim_y')},
                                          'default_nav_to_pose_bt_xml': os.path.join(
                                              nav, 'config', 'navigate_to_pose_course.xml')})}.items()),
            # The answer to a lifecycle manager can get lost, and then it waits for ever
            Node(package='drone_navigation', executable='lifecycle_watchdog', output='screen',
                 parameters=[{'groups': managed}]),
            Node(package='delivery_mission', executable='payload_scale', output='screen',
                 parameters=[sim]),
            Node(package='delivery_mission', executable='course_mission', output='screen',
                 condition=IfCondition(lc('mission')),
                 remappings=[('/quadcopter/odom', '/quadcopter/odom_est')],
                 parameters=[sim, band, {
                     'nav_mode': mode, 'goal': goal, 'map_dir': map_dir, 'table_z': -FLOOR,
                     'layer_heights': ' '.join(str(h) for h in heights), 'max_sweeps': 12,
                     'robot_radius': float(RADIUS), 'max_speed_z': num('climb_speed'),
                     # Speeding up with the cube on board the drone sank 0.27 m with 1.2 / 0.3
                     'kp_z': 2.0, 'ki_z': 0.8, 'z_integral_zone': 0.4,
                     'max_speed_xy': 1.0, 'near_speed': num('near_speed'),
                     'sweep_speed': num('sweep_speed'), 'sweep_wait': 2.3,
                     'search_height': 0.9,  # sees 1.2 m of the table, not 0.8
                     'nav_settle': 1.2, 'align_time': 1.0, 'load_wait': 0.5, 'load_retry_wait': 2.0,
                     'pause_lidar': lc('pause_lidar').lower() == 'true', 'camera_on_demand': True,
                     'pad_world': [*PAD, 0.0], 'start_yaw': start[2]}]),

        ]),
        Node(package='drone_navigation', executable='drift_trails', output='screen',
             parameters=[sim], condition=IfCondition(lc('rviz'))),
        Node(package='rviz2', executable='rviz2', output='log', parameters=[sim],
             arguments=['-d', os.path.join(nav, 'config', 'obstacle_course.rviz')],
             condition=IfCondition(lc('rviz'))),

        # --- what only the test knows ---
        Node(package='drone_navigation', executable='course_referee', output='screen',
             parameters=[sim, {'truth_topic': TRUTH, 'start': start, 'pad': list(PAD), 'csv': lc('csv'),
                               'course': os.path.join(get_package_share_directory('kuka_gazebo'),
                                                      'world', 'obstacle_course.yaml')}]),
    ]


def generate_launch_description():
    arg = DeclareLaunchArgument
    return LaunchDescription([
        # Gazebo's messages (gyroscope, motors) stay inside the computer: on the network address
        # they stop for seconds whenever the Wi-Fi reconnects, and the drone falls
        SetEnvironmentVariable('IGN_IP', '127.0.0.1'),
        arg('nav_mode', default_value='explore', choices=['explore', 'map'],
            description='explore: no map, scan and plan on the way; map: saved map + AMCL'),
        arg('gui', default_value='true', description='Gazebo window (false: much faster)'),
        arg('rviz', default_value='false', description='Open RViz too'),
        arg('drone_speed', default_value='2.0', description='Nav2 speed limit [m/s], up to 2'),
        arg('look_ahead', default_value='1.2', description='Of the Nav2 controller [s]'),
        arg('near_speed', default_value='1.2', description='Within 0.8 m of an obstacle [m/s]'),
        arg('climb_speed', default_value='1.2', description='Up and down [m/s]'),
        arg('sweep_speed', default_value='0.6', description='Up and down while mapping [m/s]'),
        arg('arm_speed', default_value='0.8', description='Speed of the long arm moves [m/s]'),
        arg('pause_lidar', default_value='true',
            description='Lidar off from the touchdown to the next take-off'),
        arg('lidar_rate', default_value='', description='Hz (default: 5 on the map, 10 exploring)'),
        arg('idle_rate', default_value='0.5', description='Hz of a sensor that is paused'),
        arg('drone_x', default_value='21.8', description='Drone station, world'),
        arg('drone_y', default_value='0.0'),
        arg('goal', default_value='20.3 0.2',
            description='Roughly where the arm is, from the start [m]; the cross is at 20.5 0.0'),
        arg('layer_heights', default_value='0.6 1.0 1.4 1.8 2.2 2.6 3.0 3.4 3.8 4.2 4.6',
            description='Flight heights above the floor'),
        arg('band_half', default_value='0.3'),
        arg('map_dir', default_value='~/ros2_ws/src/test_results/obstacle_course/maps'),
        arg('csv', default_value=''),
        arg('own_controller', default_value='true',
            description='Motors from the own estimate; false: the Gazebo controller (true state)'),
        arg('mission', default_value='true', description='false: only the drone, for tests'),
        arg('nav_delay', default_value='6.0', description='s between Gazebo and the navigation'),
        OpaqueFunction(function=setup),
    ])
