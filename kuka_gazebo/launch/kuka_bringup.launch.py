"""Bring up the KUKA KR70 + Robotiq 2F-85 in Gazebo Fortress with the full pick stack.

Started components (each can be switched off with a launch argument):
  * Gazebo world (paused): world:=depot warehouse (default) or world:=empty
  * red cube, robot (robot_state_publisher + ros_gz_sim create)
  * RGB-D camera bridge + cube and gripper detectors          (kuka_vision)
  * ros2_control: joint_state_broadcaster, computed-torque arm_controller,
    gripper_controller (spawned while paused, activated on the first physics step)
  * auto-unpause, so the controllers activate before gravity acts on the arm
  * Cartesian planner action server                            (kuka_control)
  * pick task node                                             (kuka_task)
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
    TimerAction,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def is_true(context, name):
    return LaunchConfiguration(name).perform(context).lower() in ('true', '1', 'yes')


def load_robot(context, *args, **kwargs):
    robot_name = LaunchConfiguration('robot_name').perform(context)
    namespace = LaunchConfiguration('namespace').perform(context).strip('/')
    gripper_name = LaunchConfiguration('gripper_name').perform(context)
    position_x = LaunchConfiguration('position_x').perform(context)
    position_y = LaunchConfiguration('position_y').perform(context)
    orientation_yaw = LaunchConfiguration('orientation_yaw').perform(context)
    use_sim_time = is_true(context, 'use_sim_time')
    use_control = is_true(context, 'use_ros2_control')
    controllers_file = LaunchConfiguration('controllers_file').perform(context)
    if not controllers_file:
        controllers_file = os.path.join(
            get_package_share_directory('kuka_control'), 'config', 'controllers.yaml')

    description_path = os.path.join(
        get_package_share_directory('kuka_description'),
        'urdf', 'kr70_r2100.urdf.xacro')
    robot_description_content = ParameterValue(Command([
        'xacro ', description_path,
        ' gripper_name:=', gripper_name,
        ' use_ros2_control:=', 'true' if use_control else 'false',
        ' controllers_file:=', controllers_file,
        ' namespace:=', namespace,
        ' tcp_offset:=', LaunchConfiguration('tcp_offset'),
    ]), value_type=str)
    robot_description = {'robot_description': robot_description_content}

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        namespace=namespace,
        remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')],
        parameters=[robot_description, {'use_sim_time': use_sim_time}],
        output='both')

    description_topic = f'/{namespace}/robot_description' if namespace else '/robot_description'
    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-topic', description_topic,
            '-name', robot_name,
            '-x', position_x,
            '-y', position_y,
            '-Y', orientation_yaw,
        ],
        output='both')
    actions = [robot_state_publisher, spawn_robot]
    if not use_control:
        return actions

    ns_prefix = f'/{namespace}' if namespace else ''
    controllers = ['joint_state_broadcaster', 'arm_controller']
    if gripper_name == 'robotiq_2f_85':
        controllers.append('gripper_controller')
    # One spawner, activated as a group: the switch waits for the (paused) simulation
    # to step, so the arm is under torque control from the first physics step.
    spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=controllers + [
            '--controller-manager', f'{ns_prefix}/controller_manager',
            '--activate-as-group',
            '--switch-timeout', '120',
            '--service-call-timeout', '130',
            '--controller-manager-timeout', '60',
        ],
        output='screen')

    attach_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='gripper_attach_bridge',
        arguments=[
            f'{ns_prefix}/gripper/attach@std_msgs/msg/Empty]ignition.msgs.Empty',
            f'{ns_prefix}/gripper/detach@std_msgs/msg/Empty]ignition.msgs.Empty',
            f'{ns_prefix}/gripper/attach_state@std_msgs/msg/String[ignition.msgs.StringMsg',
        ],
        output='screen')

    planner = Node(
        package='kuka_control',
        executable='cartesian_planner',
        namespace=namespace,
        parameters=[
            robot_description,
            {
                'use_sim_time': use_sim_time,
                'trajectory_topic': f'{ns_prefix}/arm_controller/joint_trajectory',
                'joint_states_topic': f'{ns_prefix}/joint_states',
                'time_law': LaunchConfiguration('time_law'),
                'max_linear_speed': ParameterValue(
                    LaunchConfiguration('max_linear_speed'), value_type=float),
                'max_angular_speed': ParameterValue(
                    LaunchConfiguration('max_angular_speed'), value_type=float),
                'settle_time': 0.3,
                'min_duration': 0.5,
            },
        ],
        output='screen')

    pick = Node(
        package='kuka_task',
        executable='pick_cube',
        namespace=namespace,
        parameters=[{
            'use_sim_time': use_sim_time,
            'move_action': f'{ns_prefix}/move_to_pose',
            'gripper_action': f'{ns_prefix}/gripper_controller/gripper_cmd',
            'tcp_topic': f'{ns_prefix}/cartesian_planner/tcp_pose',
            'attach_topic': f'{ns_prefix}/gripper/attach',
            'detach_topic': f'{ns_prefix}/gripper/detach',
            'attach_state_topic': f'{ns_prefix}/gripper/attach_state',
            'robot_x': float(position_x),
            'robot_y': float(position_y),
            'robot_yaw': float(orientation_yaw),
            'visual_correction': ParameterValue(
                LaunchConfiguration('visual_correction'), value_type=bool),
            'use_detachable_joint': ParameterValue(
                LaunchConfiguration('use_detachable_joint'), value_type=bool),
            'approach_duration': ParameterValue(
                LaunchConfiguration('approach_duration'), value_type=float),
        }],
        condition=IfCondition(LaunchConfiguration('run_pick')),
        output='screen')

    # Unpause once the controllers are loaded/configured and waiting for activation.
    # Values resolved now: the event handler below fires later, when the launch
    # configurations of an including file may no longer be in scope.
    unpause = TimerAction(
        period=float(LaunchConfiguration('unpause_delay').perform(context)),
        actions=[ExecuteProcess(
            cmd=['ign', 'service', '-s',
                 f"/world/{LaunchConfiguration('world').perform(context)}/control",
                 '--reqtype', 'ignition.msgs.WorldControl',
                 '--reptype', 'ignition.msgs.Boolean',
                 '--timeout', '5000', '--req', 'pause: false'],
            output='screen')],
        condition=IfCondition('true' if is_true(context, 'auto_start') else 'false'))

    after_spawn = RegisterEventHandler(OnProcessExit(
        target_action=spawn_robot,
        on_exit=[spawner, unpause]))

    return actions + [after_spawn, attach_bridge, planner, pick]


def generate_launch_description():
    ign_gz = LaunchConfiguration('ign_gz')
    # world:=depot (warehouse, default) or world:=empty (table only). The SDF file is
    # world/<world>_world.sdf and its <world name> must be the same string.
    world = [os.path.join(get_package_share_directory('kuka_gazebo'), 'world', ''),
             LaunchConfiguration('world'), '_world.sdf']

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': world + [' -v1', PythonExpression(
            ["'' if '", LaunchConfiguration('gui'), "'.lower() in ('true', '1') else ' -s'"])]}.items(),
        condition=IfCondition(ign_gz))

    # /clock at clock_rate Hz of simulated time (see clock_throttle.cpp)
    clock_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='clock_bridge',
        arguments=['/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock',
                   '--ros-args', '-r', '/clock:=/clock_full'],
        condition=IfCondition(ign_gz),
        output='screen')
    clock_throttle = Node(
        package='kuka_control',
        executable='clock_throttle',
        parameters=[{'rate': ParameterValue(LaunchConfiguration('clock_rate'), value_type=float)}],
        condition=IfCondition(ign_gz),
        output='screen')

    vision = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('kuka_vision'), 'launch', 'cube_vision.launch.py')),
        launch_arguments={'camera_enable_topic': LaunchConfiguration('camera_enable_topic')}.items(),
        condition=IfCondition(ign_gz))

    cube_model = os.path.join(
        get_package_share_directory('kuka_gazebo'), 'models', 'red_cube', 'model.sdf')
    spawn_cube = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-file', cube_model,
            '-name', 'red_cube',
            '-x', LaunchConfiguration('cube_x'),
            '-y', LaunchConfiguration('cube_y'),
            '-z', LaunchConfiguration('cube_z'),
        ],
        condition=IfCondition(ign_gz),
        output='both')

    return LaunchDescription([
        DeclareLaunchArgument('ign_gz', default_value='True'),
        DeclareLaunchArgument('world', default_value='depot', choices=['depot', 'empty', 'obstacle'],
                              description='depot: warehouse world, empty: table only, '
                                          'obstacle: depot with the obstacle course'),
        DeclareLaunchArgument('gui', default_value='true',
                              description='Open the Gazebo window (false = headless server)'),
        DeclareLaunchArgument('use_sim_time', default_value='True'),
        DeclareLaunchArgument('robot_name', default_value='kuka_arm'),
        DeclareLaunchArgument('namespace', default_value=''),
        DeclareLaunchArgument('gripper_name', default_value='robotiq_2f_85',
                              choices=['', 'robotiq_2f_85', 'robotiq_2f_140']),
        DeclareLaunchArgument('position_x', default_value='0.0'),
        DeclareLaunchArgument('position_y', default_value='0.0'),
        DeclareLaunchArgument('orientation_yaw', default_value='0.0'),
        DeclareLaunchArgument('cube_x', default_value='0.9'),
        DeclareLaunchArgument('cube_y', default_value='0.35'),
        DeclareLaunchArgument('cube_z', default_value='0.02'),
        DeclareLaunchArgument('use_ros2_control', default_value='true',
                              description='Load ros2_control, the controllers and the planner'),
        DeclareLaunchArgument('controllers_file', default_value='',
                              description='Controller YAML (default: kuka_control config)'),
        DeclareLaunchArgument('tcp_offset', default_value='0.135',
                              description='Gripper base to finger-pad center [m]'),
        DeclareLaunchArgument('run_pick', default_value='true',
                              description='Run the vision-guided pick sequence'),
        DeclareLaunchArgument('auto_start', default_value='true',
                              description='Unpause Gazebo once the controllers are loaded'),
        DeclareLaunchArgument('unpause_delay', default_value='4.0'),
        DeclareLaunchArgument('time_law', default_value='quintic',
                              choices=['quintic', 'trapezoidal']),
        DeclareLaunchArgument('max_linear_speed', default_value='0.5',
                              description='Max TCP speed of the Cartesian moves [m/s]'),
        DeclareLaunchArgument('max_angular_speed', default_value='1.2',
                              description='Max TCP rotation speed, e.g. the wrist turn [rad/s]'),
        DeclareLaunchArgument('approach_duration', default_value='1.0',
                              description='Duration of the final descent and of the lift [s]'),
        DeclareLaunchArgument('clock_rate', default_value='100.0',
                              description='/clock messages per simulated second'),
        DeclareLaunchArgument('camera_enable_topic', default_value='',
                              description='std_msgs/Bool: overhead camera on only while true '
                                          '(empty: always on)'),
        DeclareLaunchArgument('visual_correction', default_value='true'),
        DeclareLaunchArgument('use_detachable_joint', default_value='true'),
        gazebo,
        clock_bridge,
        clock_throttle,
        spawn_cube,
        vision,
        OpaqueFunction(function=load_robot),
    ])
