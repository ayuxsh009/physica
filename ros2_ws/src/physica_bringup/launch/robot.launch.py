# Copyright 2026 Physica contributors. Licensed under the Apache License, Version 2.0.
"""Physica control + safety pipeline (no simulator):

    RobotCommand -> motion_controller -> safety_controller -> diff_drive_driver -> wheels
"""

import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _nodes(context):
    params = LaunchConfiguration('params').perform(context)
    use_sim_time = LaunchConfiguration('use_sim_time').perform(context).lower() == 'true'
    world = LaunchConfiguration('world').perform(context)
    spawn = {'x': 0.0, 'y': 0.0, 'yaw': 0.0}
    try:
        with open(os.path.join(get_package_share_directory('physica_simulation'),
                               'config', 'worlds.yaml')) as f:
            spawn.update(yaml.safe_load(f).get(world, {}))
    except Exception:  # simulation package not installed: start at origin
        pass
    for k in ('x', 'y', 'yaw'):
        v = LaunchConfiguration(k).perform(context)
        if v != '':
            spawn[k] = float(v)
    common = {'use_sim_time': use_sim_time}
    mode = int(LaunchConfiguration('initial_mode').perform(context))
    return [
        Node(package='physica_control', executable='motion_controller', output='screen',
             parameters=[params, common, {'initial_mode': mode}]),
        Node(package='physica_safety', executable='safety_controller', output='screen',
             parameters=[params, common,
                         {'require_scan': LaunchConfiguration('require_scan').perform(context) == 'true'}]),
        Node(package='physica_control', executable='diff_drive_driver', output='screen',
             parameters=[params, common, {'initial_x': spawn['x'], 'initial_y': spawn['y'],
                                          'initial_yaw': spawn['yaw']}]),
        # odom is initialised at the spawn pose, so map == odom (no drift correction).
        Node(package='tf2_ros', executable='static_transform_publisher', output='log',
             arguments=['--frame-id', 'map', '--child-frame-id', 'odom'],
             parameters=[common]),
    ]


def generate_launch_description():
    default_params = os.path.join(get_package_share_directory('physica_bringup'), 'config', 'physica.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('params', default_value=default_params),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('world', default_value='arena'),
        DeclareLaunchArgument('initial_mode', default_value='0'),
        DeclareLaunchArgument('require_scan', default_value='true'),
        DeclareLaunchArgument('x', default_value=''),
        DeclareLaunchArgument('y', default_value=''),
        DeclareLaunchArgument('yaw', default_value=''),
        OpaqueFunction(function=_nodes),
    ])
