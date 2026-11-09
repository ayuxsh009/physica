# Copyright 2026 Physica contributors. Licensed under the Apache License, Version 2.0.
"""Phase 1: Python RobotCommand publisher -> C++ command_monitor."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    rate = LaunchConfiguration('rate_hz')
    return LaunchDescription([
        DeclareLaunchArgument('rate_hz', default_value='10.0'),
        Node(package='physica_control', executable='command_monitor', output='screen'),
        Node(package='physica_bringup', executable='demo_command_publisher', output='screen',
             parameters=[{'rate_hz': rate}]),
    ])
