"""Spawn the quadcopter in Gazebo Fortress and bridge its topics to ROS 2.

By default it spawns into an already running simulation (e.g. the KUKA world of
`ros2 launch kuka_gazebo kuka_bringup.launch.py`), ideally while it is still paused:
Fortress welds the payload model (red_cube) to the tray as soon as both exist, and
this launch releases it right after spawning. With start_gazebo:=true it starts the
KUKA world on its own (paused), spawns the drone, releases and unpauses.

ROS topics (namespace defaults to "quadcopter"):
  /quadcopter/cmd_vel              geometry_msgs/Twist   -> velocity controller
  /quadcopter/enable               std_msgs/Bool         -> arm (true) / disarm the motors
  /quadcopter/odom                 nav_msgs/Odometry     <- ground-truth odometry
  /quadcopter/imu                  sensor_msgs/Imu       <- gyroscope and accelerometer, with noise
  /quadcopter/payload/force        geometry_msgs/WrenchStamped <- load cell under the tray
  /quadcopter/joint_states         sensor_msgs/JointState (rotors) -> robot_state_publisher
  /quadcopter/payload/attach       std_msgs/Empty        -> weld the payload to the tray
  /quadcopter/payload/detach       std_msgs/Empty        -> release it
  /quadcopter/payload/attach_state std_msgs/String
  /quadcopter/camera/image, camera_info (downward camera, if use_camera)
  /quadcopter/lidar/points         sensor_msgs/PointCloud2 (3D lidar, if use_lidar)
TF frames are prefixed with "<namespace>/" so they don't clash with the KUKA's base_link.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def is_true(context, name):
    return LaunchConfiguration(name).perform(context).lower() in ('true', '1', 'yes')


def launch_setup(context, *args, **kwargs):
    name = LaunchConfiguration('robot_name').perform(context)
    ns = LaunchConfiguration('namespace').perform(context).strip('/')
    use_sim_time = is_true(context, 'use_sim_time')
    use_camera = is_true(context, 'use_camera')
    use_lidar = is_true(context, 'use_lidar')

    xacro_file = os.path.join(
        get_package_share_directory('quadcopter_description'), 'urdf', 'quadcopter.urdf.xacro')
    robot_description = ParameterValue(Command([
        'xacro ', xacro_file,
        ' namespace:=', ns,
        ' payload_model:=', LaunchConfiguration('payload_model'),
        ' payload_link:=', LaunchConfiguration('payload_link'),
        ' use_camera:=', 'true' if use_camera else 'false',
        ' use_lidar:=', 'true' if use_lidar else 'false',
        ' lidar_rate:=', LaunchConfiguration('lidar_rate'),
        ' lidar_noise:=', LaunchConfiguration('lidar_noise'),
        ' own_controller:=', LaunchConfiguration('own_controller'),
        ' camera_rate:=', LaunchConfiguration('camera_rate'),
    ]), value_type=str)

    actions = []

    if is_true(context, 'start_gazebo'):
        world_name = LaunchConfiguration('world').perform(context)
        world = os.path.join(
            get_package_share_directory('kuka_gazebo'), 'world', f'{world_name}_world.sdf')
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('kuka_gazebo'), 'launch', 'gazebo.launch.py')),
            launch_arguments={'sdf_file': world, 'window': LaunchConfiguration('gui')}.items()))  # starts paused
        actions.append(Node(
            package='ros_gz_bridge', executable='parameter_bridge', name='clock_bridge',
            arguments=['/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock'],
            output='screen'))

    actions.append(Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        namespace=ns,
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': use_sim_time,
            'frame_prefix': f'{ns}/',
        }],
        output='both'))

    spawn = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-topic', f'/{ns}/robot_description',
            '-name', name,
            '-x', LaunchConfiguration('x'),
            '-y', LaunchConfiguration('y'),
            '-z', LaunchConfiguration('z'),
            '-Y', LaunchConfiguration('yaw'),
        ],
        output='both')
    actions.append(spawn)

    # Fortress 6.18 welds the payload model to the tray as soon as both exist
    # (initial_attach is ignored), so release it once after spawning. Works while
    # the simulation is paused, since it only sends a transport message.
    # If the world is running when the drone appears, the weld yanks the payload
    # across the table before the release arrives: spawn while paused (the
    # standalone world below starts paused and is unpaused after the release).
    after_spawn = []
    if is_true(context, 'release_payload_at_start'):
        release = ExecuteProcess(
            cmd=['bash', '-c',
                 f'for i in 1 2 3 4 5; do ign topic -t /{ns}/payload/detach '
                 f'-m ignition.msgs.Empty -p "unused: true"; sleep 0.5; done'],
            output='screen')
        after_spawn.append(release)
    if is_true(context, 'start_gazebo'):
        unpause = ExecuteProcess(
            cmd=['ign', 'service', '-s',
                 f"/world/{LaunchConfiguration('world').perform(context)}/control",
                 '--reqtype', 'ignition.msgs.WorldControl',
                 '--reptype', 'ignition.msgs.Boolean',
                 '--timeout', '5000', '--req', 'pause: false'],
            output='screen')
        if after_spawn:
            after_spawn.append(RegisterEventHandler(OnProcessExit(
                target_action=after_spawn[0], on_exit=[unpause])))
        else:
            after_spawn.append(unpause)
    if after_spawn:
        actions.append(RegisterEventHandler(OnProcessExit(
            target_action=spawn, on_exit=after_spawn)))

    bridge_args = [
        f'/{ns}/cmd_vel@geometry_msgs/msg/Twist]ignition.msgs.Twist',
        f'/{ns}/enable@std_msgs/msg/Bool]ignition.msgs.Boolean',
        f'/model/{name}/odometry@nav_msgs/msg/Odometry[ignition.msgs.Odometry',
        f'/{ns}/joint_states@sensor_msgs/msg/JointState[ignition.msgs.Model',
        f'/{ns}/imu@sensor_msgs/msg/Imu[ignition.msgs.IMU',
        f'/{ns}/payload/force@geometry_msgs/msg/WrenchStamped[ignition.msgs.Wrench',
        f'/{ns}/payload/attach@std_msgs/msg/Empty]ignition.msgs.Empty',
        f'/{ns}/payload/detach@std_msgs/msg/Empty]ignition.msgs.Empty',
        f'/{ns}/payload/attach_state@std_msgs/msg/String[ignition.msgs.StringMsg',
    ]
    # The sensors have their own bridge: their large messages must not delay the commands.
    # (Not a lazy one: a sensor without listeners catches up later, see sensor_throttle.cpp.)
    sensor_args = []
    if use_camera:
        sensor_args += [
            f'/{ns}/camera/image@sensor_msgs/msg/Image[ignition.msgs.Image',
            f'/{ns}/camera/camera_info@sensor_msgs/msg/CameraInfo[ignition.msgs.CameraInfo',
        ]
    if use_lidar:
        sensor_args += [
            f'/{ns}/lidar/points@sensor_msgs/msg/PointCloud2[ignition.msgs.PointCloudPacked',
        ]
    actions.append(Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='quadcopter_bridge',
        arguments=bridge_args + [
            '--ros-args', '-r', f'/model/{name}/odometry:='
            + (LaunchConfiguration('truth_topic').perform(context) or f'/{ns}/odom')],
        parameters=[{'use_sim_time': use_sim_time}],
        output='screen'))
    if sensor_args:
        actions.append(Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name='quadcopter_sensor_bridge',
            arguments=sensor_args,
            parameters=[{'use_sim_time': use_sim_time}],
            output='screen'))

    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('start_gazebo', default_value='false',
                              description='Also start Gazebo with the KUKA world'),
        DeclareLaunchArgument('world', default_value='depot', choices=['depot', 'empty'],
                              description='With start_gazebo: kuka_gazebo world to load'),
        DeclareLaunchArgument('gui', default_value='true',
                              description='With start_gazebo: open the Gazebo GUI'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('robot_name', default_value='quadcopter',
                              description='Gazebo model name'),
        DeclareLaunchArgument('namespace', default_value='quadcopter'),
        DeclareLaunchArgument('x', default_value='1.0'),
        DeclareLaunchArgument('y', default_value='-0.5'),
        DeclareLaunchArgument('z', default_value='0.07',
                              description='Spawn height; the feet are 52 mm below base_link'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        DeclareLaunchArgument('payload_model', default_value='red_cube'),
        DeclareLaunchArgument('payload_link', default_value='cube_link'),
        DeclareLaunchArgument('use_camera', default_value='true'),
        DeclareLaunchArgument('use_lidar', default_value='true',
                              description='3D lidar, point cloud on /<ns>/lidar/points'),
        DeclareLaunchArgument('lidar_rate', default_value='10', description='Hz'),
        DeclareLaunchArgument('lidar_noise', default_value='0.0', description='Of the range [m]'),
        DeclareLaunchArgument('own_controller', default_value='false',
                              description='true: no Gazebo controller, drone_control commands the '
                                          'motors'),
        DeclareLaunchArgument('truth_topic', default_value='',
                              description='Gazebo true pose (default /<ns>/odom)'),
        DeclareLaunchArgument('camera_rate', default_value='10', description='Hz'),
        DeclareLaunchArgument('release_payload_at_start', default_value='true',
                              description='Detach the payload welded at startup by Fortress'),
        OpaqueFunction(function=launch_setup),
    ])
