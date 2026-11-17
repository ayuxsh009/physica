# Copyright 2026 Physica contributors. Licensed under the Apache License, Version 2.0.
"""Full Physica stack: Gazebo + control/safety + perception + autonomy (+ gateway, metrics).

    ros2 launch physica_bringup full.launch.py world:=warehouse headless:=true
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _pkg_exists(name):
    try:
        get_package_share_directory(name)
        return True
    except Exception:  # noqa: BLE001
        return False


def generate_launch_description():
    share = get_package_share_directory('physica_bringup')
    params = os.path.join(share, 'config', 'physica.yaml')
    sim_robot = os.path.join(share, 'launch', 'sim_robot.launch.py')
    lc = LaunchConfiguration
    args = {
        'world': 'arena', 'headless': 'false', 'camera': 'true', 'initial_mode': '0',
        'perception': 'true', 'detector': 'classical', 'gateway': 'true', 'metrics': 'true',
    }
    ld = [DeclareLaunchArgument(k, default_value=v) for k, v in args.items()]
    ld.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(sim_robot), launch_arguments={
        k: lc(k) for k in ('world', 'headless', 'camera', 'initial_mode')}.items()))
    model = os.path.join(get_package_share_directory('physica_perception'), 'models', 'yolox_nano.onnx') \
        if _pkg_exists('physica_perception') else ''
    # Python nodes run on wall time (use_sim_time false). With sim time, rclpy processes every
    # /clock message (250 Hz from Gazebo) in Python: measured ~1 CPU core for autonomy_node
    # (101% -> 29%) and 20% -> 1% for lidar_node. They need no sim clock: all their decisions use
    # the monotonic clock, and perception outputs copy the sim-time stamp of their input.
    ld += [
        Node(package='physica_perception', executable='perception_node', output='screen',
             condition=IfCondition(lc('perception')),
             parameters=[{'use_sim_time': False, 'detector': lc('detector'), 'model_path': model}]),
        Node(package='physica_perception', executable='lidar_node', output='screen',
             parameters=[{'use_sim_time': False}]),
        Node(package='physica_autonomy', executable='autonomy_node', output='screen',
             parameters=[{'use_sim_time': False, 'world': lc('world')}]),
    ]
    if _pkg_exists('physica_network'):
        ld.append(Node(package='physica_network', executable='network_gateway', output='screen',
                       condition=IfCondition(lc('gateway')), parameters=[params, {'use_sim_time': True}]))
    if _pkg_exists('physica_benchmark'):
        ld.append(Node(package='physica_benchmark', executable='metrics_collector', output='screen',
                       condition=IfCondition(lc('metrics')), parameters=[{'use_sim_time': True}]))
    return LaunchDescription(ld)
