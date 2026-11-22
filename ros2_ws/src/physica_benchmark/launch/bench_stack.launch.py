# Copyright 2026 Physica contributors. Licensed under the Apache License, Version 2.0.
"""Stack used by benchmarks/run_benchmarks.py: control + safety + driver (no simulator,
LiDAR check disabled), network gateway, latency probe, metrics collector. Wall-clock time."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('physica_bringup')
    params = os.path.join(share, 'config', 'physica.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('tcp_port', default_value='7400'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'robot.launch.py')),
            launch_arguments={'use_sim_time': 'false', 'require_scan': 'false'}.items()),
        Node(package='physica_network', executable='network_gateway', output='log',
             parameters=[params, {'tcp_port': LaunchConfiguration('tcp_port')}]),
        Node(package='physica_benchmark', executable='latency_probe', output='log'),
        Node(package='physica_benchmark', executable='metrics_collector', output='log'),
    ])
