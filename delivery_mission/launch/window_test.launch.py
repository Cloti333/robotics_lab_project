"""Window test: can the drone map, localize and fly through a window it knows nothing about?

Empty depot, one wall across it (x = 0) with a single window, the drone hovering on one side.
Its goal is on the other side, given relative to its start. Separate from the delivery
mission: own world, own map folder.

  ros2 launch delivery_mission window_test.launch.py start_z:=3.5
  ros2 launch delivery_mission window_test.launch.py start_z:=0.5 window_z:=3.4 window_y:=-3.0

World frame: floor at z = 0. The drone is told none of start_x/y/z, window_*, nor its height.
"""

import os
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction, TimerAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from nav2_common.launch import RewrittenYaml

THICKNESS = 0.2
Y_MIN, Y_MAX, TOP = -7.63, 7.37, 9.4  # inside of the depot; the roof is at 8.5 .. 9.6


def wall_sdf(y, z, width, height):
    """The wall at x = 0 as the four boxes around the window."""
    left, right, low, high = y - width / 2, y + width / 2, z - height / 2, z + height / 2
    if left <= Y_MIN or right >= Y_MAX or low <= 0.0 or high >= 8.0:
        raise ValueError("the window does not fit in the wall")
    parts = {'below': (Y_MIN, Y_MAX, 0.0, low), 'above': (Y_MIN, Y_MAX, high, TOP),
             'right': (Y_MIN, left, low, high), 'left': (right, Y_MAX, low, high)}
    out = "<model name='window_wall'><static>true</static><link name='link'>"
    for name, (y0, y1, z0, z1) in parts.items():
        shape = (f"<pose>0 {(y0 + y1) / 2} {(z0 + z1) / 2} 0 0 0</pose><geometry><box>"
                 f"<size>{THICKNESS} {y1 - y0} {z1 - z0}</size></box></geometry>")
        out += (f"<collision name='{name}'>{shape}</collision><visual name='{name}'>{shape}"
                "<material><ambient>0.75 0.45 0.3 1</ambient><diffuse>0.75 0.45 0.3 1</diffuse>"
                "</material></visual>")
    return out + "</link></model>"


def setup(context, *args, **kwargs):
    lc = lambda name: LaunchConfiguration(name).perform(context)  # noqa: E731
    num = lambda name: float(lc(name))  # noqa: E731
    nav = get_package_share_directory('drone_navigation')
    sim = {'use_sim_time': True}
    map_dir = os.path.expanduser(lc('map_dir'))
    heights = [float(v) for v in lc('layer_heights').replace(',', ' ').split()]
    band = {'band_half': num('band_half')}
    window = [num('window_y'), num('window_z'), num('window_width'), num('window_height')]
    start = [num('start_x'), num('start_y'), num('start_yaw')]
    goal = [float(v) for v in lc('goal').replace(',', ' ').split()]

    with open(os.path.join(nav, 'worlds', 'window_world.sdf')) as f:
        world = f.read().replace('<!-- WINDOW_WALL -->', wall_sdf(*window))
    path = os.path.join(tempfile.mkdtemp(prefix='window_test_'), 'window_world.sdf')
    with open(path, 'w') as f:
        f.write(world)

    nav2_params = os.path.join(nav, 'config', 'nav2_params.yaml')
    lifecycle = {'autostart': True, 'node_names': ['planner_server']}
    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
            launch_arguments={'gz_args': path + ' -v1' + (
                '' if lc('gui').lower() == 'true' else ' -s')}.items()),
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='clock_bridge',
             arguments=['/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock'], output='screen'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('quadcopter_description'), 'launch',
                'spawn_quadcopter.launch.py')),
            launch_arguments={'x': lc('start_x'), 'y': lc('start_y'), 'z': lc('start_z'),
                              'yaw': lc('start_yaw'), 'use_camera': 'false',
                              'release_payload_at_start': 'false'}.items()),
        # Unpause when the mission node is already asking for a hover
        TimerAction(period=num('unpause_after'), actions=[ExecuteProcess(
            cmd=['ign', 'service', '-s', '/world/window/control',
                 '--reqtype', 'ignition.msgs.WorldControl', '--reptype', 'ignition.msgs.Boolean',
                 '--timeout', '5000', '--req', 'pause: false'], output='screen')]),

        # --- what the drone has: lidar height, SLAM, layer maps, Nav2 ---
        Node(package='drone_navigation', executable='lidar_odom', output='screen',
             parameters=[sim, {'scale_error': num('scale_error'), 'yaw_drift': num('yaw_drift')}]),
        Node(package='drone_navigation', executable='cloud_slicer', output='screen',
             parameters=[sim, band, {'slam_min_z': 0.5, 'slam_max_z': 1.5,
                                     'initial_layer_z': heights[0]}]),
        Node(package='drone_navigation', executable='layer_mapper', output='screen',
             parameters=[sim, band, {
                 'layer_heights': heights, 'initial_layer_z': heights[0], 'map_dir': map_dir,
                 'origin_x': -12.0, 'origin_y': -11.0, 'width': 36.0, 'height': 22.0,
                 'voxel_min_z': 0.15, 'voxel_max_z': 8.0, 'free_range': 14.0}]),
        Node(package='slam_toolbox', executable='async_slam_toolbox_node', name='slam_toolbox',
             parameters=[os.path.join(nav, 'config', 'slam_toolbox.yaml'), sim], output='screen'),
        Node(package='nav2_planner', executable='planner_server', name='planner_server',
             namespace='height_planner', output='screen',
             parameters=[os.path.join(nav, 'config', 'height_planner.yaml')]),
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
                                      'odom_topic': '/quadcopter/odom_est',
                                      'default_nav_to_pose_bt_xml': os.path.join(
                                          nav, 'config', 'navigate_to_pose_drone.xml')})}.items()),
        Node(package='delivery_mission', executable='window_mission', output='screen',
             remappings=[('/quadcopter/odom', '/quadcopter/odom_est')],
             parameters=[sim, band, {
                 'nav_mode': 'explore', 'goal': goal, 'map_dir': map_dir,
                 'layer_heights': ' '.join(str(h) for h in heights),
                 'approach_min': 0.0, 'approach_max': 1.0}]),

        # --- what only the test knows ---
        Node(package='drone_navigation', executable='window_referee', output='screen',
             parameters=[sim, {'start': start, 'goal': goal, 'window': window,
                               'wall_half': THICKNESS / 2, 'csv': lc('csv')}]),
    ]


def generate_launch_description():
    arg = DeclareLaunchArgument
    return LaunchDescription([
        arg('gui', default_value='true'),
        arg('start_x', default_value='-6.0', description='World; the wall is at x = 0'),
        arg('start_y', default_value='-1.5'),
        arg('start_z', default_value='1.5', description='Start height above the floor [m]'),
        arg('start_yaw', default_value='0.0'),
        arg('goal', default_value='12.0 0.0',
            description='Goal x y relative to the start (12 m ahead: 6 m behind the wall)'),
        arg('window_y', default_value='2.0', description='Centre of the window, world'),
        arg('window_z', default_value='2.1', description='Centre, above the floor'),
        arg('window_width', default_value='1.6'),
        arg('window_height', default_value='1.2'),
        arg('layer_heights', default_value='0.6 1.0 1.4 1.8 2.2 2.6 3.0 3.4 3.8 4.2 4.6',
            description='Flight heights above the floor'),
        arg('band_half', default_value='0.3'),
        arg('scale_error', default_value='0.02', description='Odometry drift: 2 cm per metre'),
        arg('yaw_drift', default_value='0.002', description='Odometry drift: rad per metre'),
        arg('map_dir', default_value='~/ros2_ws/src/test_results/window_test/maps'),
        arg('csv', default_value='', description='Referee samples (true and estimated pose)'),
        arg('unpause_after', default_value='8.0'),
        OpaqueFunction(function=setup),
    ])
