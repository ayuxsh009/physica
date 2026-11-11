# Copyright 2026 Physica contributors. Licensed under the Apache License, Version 2.0.
"""robot_state_publisher for the Physica Bot (URDF from xacro)."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    xacro_file = PathJoinSubstitution(
        [FindPackageShare('physica_description'), 'urdf', 'physica_bot.urdf.xacro'])
    description = ParameterValue(
        Command(['xacro ', xacro_file, ' camera:=', LaunchConfiguration('camera')]), value_type=str)
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('camera', default_value='true'),
        Node(package='robot_state_publisher', executable='robot_state_publisher', output='screen',
             parameters=[{'robot_description': description,
                          'use_sim_time': LaunchConfiguration('use_sim_time')}]),
    ])
