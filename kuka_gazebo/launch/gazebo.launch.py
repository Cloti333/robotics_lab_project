"""Gazebo with one world, paused: the server and, if wanted, the window.

They are started separately on purpose. Started together (`ign gazebo world.sdf`), the server
waits until the window tells it which world to load, and when that one message gets lost,
Gazebo hangs. Closing the window ends the whole launch. For that the server is started
directly: ros_gz_sim's gz_sim.launch.py puts a shell in between, which takes the stop signal
and leaves the server running. Two servers give the robots two clocks and mixed sensor data,
so the launch also refuses to start next to a running one.

The worlds use the local depot model, kuka_gazebo/models/depot. It is not in the repository
(101 MB): without it, this launch uses a copy of the world with the model's address on Gazebo
Fuel, and Gazebo downloads it (82 MB, once per container).
"""

import os
import subprocess
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction, Shutdown)
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration

FUEL = 'https://fuel.gazebosim.org/1.0/OpenRobotics/models/Depot'


def with_fuel_model(text):
    """The world text with the depot model from Gazebo Fuel instead of the local one."""
    return (text.replace('model://depot</uri>', f'{FUEL}</uri>')
            .replace('model://depot/', f'{FUEL}/6/files/'))


def already_running():
    """True if a Gazebo server answers (same IGN_PARTITION, also from another container)."""
    # On the network address and on the internal one (IGN_IP, see obstacle_course.launch.py)
    outside = {k: v for k, v in os.environ.items() if k != 'IGN_IP'}
    for env in (outside, {**outside, 'IGN_IP': '127.0.0.1'}):
        try:
            topics = subprocess.run(['ign', 'topic', '-l'], capture_output=True, text=True,
                                    timeout=10, env=env).stdout
        except subprocess.TimeoutExpired:
            continue
        if any(t.startswith('/world/') for t in topics.split()):
            return True
    return False


def start_server(context):
    if already_running():
        raise RuntimeError(
            'Another Gazebo simulation is still running: close it first. To find it, in every '
            'open container: pgrep -af "ign gazebo"')
    share = get_package_share_directory('kuka_gazebo')
    world = LaunchConfiguration('sdf_file').perform(context)
    actions = []
    if not os.path.exists(os.path.join(share, 'models', 'depot', 'meshes', 'Depot.dae')):
        with open(world) as f:
            text = f.read()
        if 'model://depot' in text:
            world = os.path.join(tempfile.mkdtemp(prefix='fuel_world_'), os.path.basename(world))
            with open(world, 'w') as f:
                f.write(with_fuel_model(text))
            actions.append(LogInfo(msg=(
                'No local depot model: Gazebo downloads it (82 MB), and its window does not '
                'respond until then. See kuka_gazebo/models/depot/ATTRIBUTION.md')))
    plugins = [os.environ.get(v, '') for v in ('IGN_GAZEBO_SYSTEM_PLUGIN_PATH', 'LD_LIBRARY_PATH')]
    return actions + [ExecuteProcess(
        cmd=['ign', 'gazebo', world, '-v1', '-s'], output='screen',
        additional_env={'IGN_GAZEBO_SYSTEM_PLUGIN_PATH': os.pathsep.join(plugins)})]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('sdf_file', description='World file'),
        DeclareLaunchArgument('window', default_value='true'),
        OpaqueFunction(function=start_server),
        ExecuteProcess(
            cmd=['ign', 'gazebo', '-g', '-v1'], output='screen',
            condition=IfCondition(LaunchConfiguration('window')),
            on_exit=Shutdown(reason='the Gazebo window was closed')),
    ])
