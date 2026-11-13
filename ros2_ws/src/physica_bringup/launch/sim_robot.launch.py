# Copyright 2026 Physica contributors. Licensed under the Apache License, Version 2.0.
"""Gazebo + robot model + control/safety pipeline. Phase 2 demo."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    sim = os.path.join(get_package_share_directory('physica_simulation'), 'launch', 'sim.launch.py')
    robot = os.path.join(get_package_share_directory('physica_bringup'), 'launch', 'robot.launch.py')
    args = ['world', 'headless', 'camera', 'initial_mode']
    defaults = {'world': 'arena', 'headless': 'false', 'camera': 'true', 'initial_mode': '0'}
    return LaunchDescription(
        [DeclareLaunchArgument(a, default_value=defaults[a]) for a in args] + [
            IncludeLaunchDescription(PythonLaunchDescriptionSource(sim), launch_arguments={
                'world': LaunchConfiguration('world'), 'headless': LaunchConfiguration('headless'),
                'camera': LaunchConfiguration('camera')}.items()),
            IncludeLaunchDescription(PythonLaunchDescriptionSource(robot), launch_arguments={
                'world': LaunchConfiguration('world'),
                'initial_mode': LaunchConfiguration('initial_mode')}.items()),
        ])
