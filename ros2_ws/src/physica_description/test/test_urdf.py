# Copyright 2026 Physica contributors. Licensed under the Apache License, Version 2.0.
"""The xacro must expand and contain the joints/sensors the rest of the stack relies on."""

import os
import subprocess
import xml.etree.ElementTree as ET

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
XACRO = os.path.join(HERE, '..', 'urdf', 'physica_bot.urdf.xacro')


@pytest.fixture(scope='module')
def urdf():
    out = subprocess.run(
        ['xacro', XACRO, 'controllers_file:=/tmp/controllers.yaml'],
        check=True, capture_output=True, text=True).stdout
    return ET.fromstring(out)


def test_wheel_joints_are_continuous(urdf):
    joints = {j.get('name'): j for j in urdf.findall('joint')}  # top-level only, not ros2_control
    for name in ('left_wheel_joint', 'right_wheel_joint'):
        assert joints[name].get('type') == 'continuous'


def test_wheel_geometry_matches_driver_defaults(urdf):
    joints = {j.get('name'): j for j in urdf.findall('joint')}  # top-level only, not ros2_control
    ly = float(joints['left_wheel_joint'].find('origin').get('xyz').split()[1])
    ry = float(joints['right_wheel_joint'].find('origin').get('xyz').split()[1])
    assert ly - ry == pytest.approx(0.34)  # diff_drive_driver wheel_separation default
    radius = [c.get('radius') for link in urdf.iter('link') if link.get('name') == 'left_wheel'
              for c in link.iter('cylinder')][0]
    assert float(radius) == pytest.approx(0.06)  # wheel_radius default


def test_sensors_present(urdf):
    sensors = {s.get('name'): s.get('type') for s in urdf.iter('sensor')}
    assert sensors == {'lidar': 'gpu_lidar', 'camera': 'camera', 'imu': 'imu'}


def test_lidar_offset_matches_safety_param(urdf):
    joints = {j.get('name'): j for j in urdf.findall('joint')}  # top-level only, not ros2_control
    x = float(joints['lidar_joint'].find('origin').get('xyz').split()[0])
    assert x == pytest.approx(0.10)


def test_ros2_control_velocity_interfaces(urdf):
    rc = urdf.find('ros2_control')
    names = {j.get('name') for j in rc.iter('joint')}
    assert names == {'left_wheel_joint', 'right_wheel_joint'}
    for j in rc.iter('joint'):
        assert j.find('command_interface').get('name') == 'velocity'


def test_all_links_have_inertia_except_frames(urdf):
    frames = {'base_footprint', 'camera_optical_frame'}
    for link in urdf.iter('link'):
        if link.get('name') not in frames:
            assert link.find('inertial') is not None, link.get('name')
