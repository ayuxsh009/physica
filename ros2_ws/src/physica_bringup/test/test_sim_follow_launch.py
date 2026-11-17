# Copyright 2026 Physica contributors. Licensed under the Apache License, Version 2.0.
"""Gazebo integration test (headless, arena, camera on): the classical colour detector finds
the red cylinder (3.5, 3.0) with LiDAR-fused distance, and autonomy_node follows it:
SEARCHING (rotate) -> TRACKING_TARGET -> approach to ~0.9 m."""

import math
import os
import sys
import time
import unittest

import launch
import pytest as _pytest

if os.environ.get('PHYSICA_SKIP_SIM_TESTS') == '1':
    _pytest.skip('Gazebo tests disabled (PHYSICA_SKIP_SIM_TESTS=1)', allow_module_level=True)
import launch_testing
import launch_testing.actions
import pytest
import rclpy
from ament_index_python.packages import get_package_share_directory
from launch.launch_description_sources import PythonLaunchDescriptionSource
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from std_msgs.msg import String

sys.path.insert(0, os.path.dirname(__file__))
from sim_harness import SimHarness  # noqa: E402

from physica_interfaces.msg import DetectedObjectArray  # noqa: E402

TARGET = (3.5, 3.0)
TARGET_RADIUS = 0.15


@pytest.mark.launch_test
def generate_test_description():
    full = os.path.join(get_package_share_directory('physica_bringup'), 'launch', 'full.launch.py')
    return launch.LaunchDescription([
        launch.actions.IncludeLaunchDescription(
            PythonLaunchDescriptionSource(full),
            launch_arguments={'world': 'arena', 'headless': 'true', 'camera': 'true',
                              'perception': 'true', 'gateway': 'false', 'metrics': 'false'}.items()),
        launch_testing.actions.ReadyToTest(),
    ])


class TestFollow(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.h = SimHarness('follow_test')

    @classmethod
    def tearDownClass(cls):
        cls.h.close()
        rclpy.shutdown()

    def test_follow_red_target(self):
        h = self.h
        objects, states = [], []
        h.node.create_subscription(DetectedObjectArray, '/physica/perception/objects',
                                   lambda m: objects.append(m), qos_profile_sensor_data)
        h.node.create_subscription(String, '/physica/autonomy/state', lambda m: states.append(m.data),
                                   QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                                              durability=DurabilityPolicy.TRANSIENT_LOCAL))
        follow = h.node.create_publisher(String, '/physica/autonomy/follow_target', 10)
        self.assertTrue(h.wait_for(lambda: h.pose('gt') and h.safety and h.safety.level == 0, 120))
        self.assertTrue(h.wait_for(lambda: len(objects) > 5, 60), 'perception not publishing')

        time.sleep(2.0)
        t0 = time.monotonic()
        follow.publish(String(data='red'))

        def close_enough():
            g = h.pose('gt')
            return math.dist(g[:2], TARGET) - TARGET_RADIUS < 1.3 and states and states[-1] == 'TRACKING_TARGET'
        reached = h.wait_for(close_enough, 120)
        g = h.pose('gt')
        surface = math.dist(g[:2], TARGET) - TARGET_RADIUS
        reds = [o for m in objects[-30:] for o in m.objects if o.class_name == 'red']
        fused = [o.distance_m for o in reds if math.isfinite(o.distance_m)]
        proc = [m.processing_time_ms for m in objects[-50:]]
        print(f'[metric] follow_reached={reached} time_s={time.monotonic() - t0:.1f} '
              f'gt_distance_to_target_surface_m={surface:.2f} red_detections={len(reds)} '
              f'fused_distance_m={fused[-1] if fused else float("nan"):.2f} '
              f'perception_ms_mean={sum(proc) / max(1, len(proc)):.1f} states={sorted(set(states))}')
        follow.publish(String(data='stop'))
        self.assertTrue(reached, 'did not approach the red target')
        self.assertIn('SEARCHING', states)
        self.assertGreater(len(reds), 0)
        self.assertTrue(fused, 'no LiDAR-fused distance for the red target')
        # Fused range should be near the true surface distance from the LiDAR (+0.1 m ahead of base).
        self.assertLess(abs(fused[-1] - surface), 0.5)
        self.assertGreater(surface, 0.3, 'robot got too close to the target')
