# Copyright 2026 Physica contributors. Licensed under the Apache License, Version 2.0.
"""Gazebo Harmonic + Physica Bot + ros_gz_bridge + ros2_control controllers.

    ros2 launch physica_simulation sim.launch.py world:=warehouse headless:=true
"""

import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
                            OpaqueFunction, RegisterEventHandler, SetEnvironmentVariable)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def gz_partition():
    """GZ_PARTITION if set; otherwise derived from ROS_DOMAIN_ID ('' = Gazebo default for
    domain 0, so plain `gz` / `ros2 run ros_gz_sim create` commands work without extra setup)."""
    if os.environ.get('GZ_PARTITION'):
        return os.environ['GZ_PARTITION']
    domain = os.environ.get('ROS_DOMAIN_ID', '0') or '0'
    return '' if domain == '0' else f'physica_d{domain}'


def _setup(context):
    sim_share = get_package_share_directory('physica_simulation')
    desc_share = get_package_share_directory('physica_description')
    world = LaunchConfiguration('world').perform(context)
    headless = LaunchConfiguration('headless').perform(context).lower() == 'true'
    with open(os.path.join(sim_share, 'config', 'worlds.yaml')) as f:
        spawn = yaml.safe_load(f).get(world, {'x': 0.0, 'y': 0.0, 'yaw': 0.0})
    for k in ('x', 'y', 'yaw'):
        v = LaunchConfiguration(k).perform(context)
        if v != '':
            spawn[k] = float(v)
    world_file = world if world.endswith('.sdf') else os.path.join(sim_share, 'worlds', f'{world}.sdf')

    gz_cmd = ['gz', 'sim', '-r', '-v', LaunchConfiguration('gz_verbosity').perform(context)]
    if headless:
        gz_cmd += ['-s', '--headless-rendering']
    gz_cmd.append(world_file)

    spawn_entity = Node(
        package='ros_gz_sim', executable='create', output='screen',
        arguments=['-world', os.path.splitext(os.path.basename(world_file))[0],
                   '-name', 'physica_bot', '-topic', 'robot_description',
                   '-x', str(spawn['x']), '-y', str(spawn['y']), '-z', '0.02',
                   '-Y', str(spawn['yaw'])])
    spawners = [
        Node(package='controller_manager', executable='spawner', output='screen',
             arguments=[name, '--controller-manager', '/controller_manager',
                        '--controller-manager-timeout', '120'])
        for name in ('joint_state_broadcaster', 'wheel_velocity_controller')
    ]
    partition = [SetEnvironmentVariable('GZ_PARTITION', gz_partition())] if gz_partition() else []
    return partition + [
        # Keep gz-transport on loopback (no multicast on the LAN) and give every ROS domain its
        # own Gazebo partition: gz-transport ignores ROS_DOMAIN_ID, so two simulations on one
        # machine otherwise exchange sensor and ground-truth topics (observed).
        SetEnvironmentVariable('GZ_IP', '127.0.0.1'),
        SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH',
                               os.pathsep.join([os.path.join(sim_share, 'worlds'),
                                                os.path.dirname(desc_share),
                                                os.environ.get('GZ_SIM_RESOURCE_PATH', '')])),
        ExecuteProcess(cmd=gz_cmd, output='screen', name='gz_sim'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(desc_share, 'launch', 'description.launch.py')),
            launch_arguments={'use_sim_time': 'true',
                              'camera': LaunchConfiguration('camera')}.items()),
        Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
             parameters=[{'config_file': os.path.join(sim_share, 'config', 'bridge.yaml'),
                          'use_sim_time': True}]),
        spawn_entity,
        RegisterEventHandler(OnProcessExit(target_action=spawn_entity, on_exit=spawners)),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='arena',
                              description='arena | warehouse | obstacle_course | object_tracking | path.sdf'),
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('camera', default_value='true'),
        DeclareLaunchArgument('gz_verbosity', default_value='2'),
        DeclareLaunchArgument('x', default_value=''),
        DeclareLaunchArgument('y', default_value=''),
        DeclareLaunchArgument('yaw', default_value=''),
        OpaqueFunction(function=_setup),
    ])
