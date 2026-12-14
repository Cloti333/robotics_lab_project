"""Gazebo with one world, paused: the server and, if wanted, the window.

They are started separately on purpose. Started together (`ign gazebo world.sdf`), the server
waits until the window tells it which world to load, and when that one message gets lost,
Gazebo hangs. Closing the window ends the whole launch.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, Shutdown)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('sdf_file', description='World file'),
        DeclareLaunchArgument('window', default_value='true'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
            launch_arguments={'gz_args': [LaunchConfiguration('sdf_file'), ' -v1 -s']}.items()),
        ExecuteProcess(
            cmd=['ign', 'gazebo', '-g', '-v1'], output='screen',
            condition=IfCondition(LaunchConfiguration('window')),
            on_exit=Shutdown(reason='the Gazebo window was closed')),
    ])
