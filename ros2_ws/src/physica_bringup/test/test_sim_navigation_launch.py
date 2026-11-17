# Copyright 2026 Physica contributors. Licensed under the Apache License, Version 2.0.
"""Gazebo integration test (headless, warehouse): NavigateToGoal -> A* in autonomy_node ->
FollowPath in the C++ motion_controller -> safety -> driver -> Gazebo. Success is judged on
simulator ground truth, not on the robot's own odometry."""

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
from rclpy.action import ActionClient

sys.path.insert(0, os.path.dirname(__file__))
from sim_harness import SimHarness  # noqa: E402

from physica_interfaces.action import NavigateToGoal  # noqa: E402

GOAL = (8.5, 3.0)


@pytest.mark.launch_test
def generate_test_description():
    full = os.path.join(get_package_share_directory('physica_bringup'), 'launch', 'full.launch.py')
    return launch.LaunchDescription([
        launch.actions.IncludeLaunchDescription(
            PythonLaunchDescriptionSource(full),
            # Full perception load on purpose: the replan-thrash bug (scan projected with a stale
            # pose) only appeared with the camera rendering.
            launch_arguments={'world': 'warehouse', 'headless': 'true', 'camera': 'true',
                              'perception': 'true', 'gateway': 'true', 'metrics': 'true'}.items()),
        launch_testing.actions.ReadyToTest(),
    ])


class TestNavigation(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.h = SimHarness('nav_test')

    @classmethod
    def tearDownClass(cls):
        cls.h.close()
        rclpy.shutdown()

    def test_navigate_across_warehouse(self):
        h = self.h
        self.assertTrue(h.wait_for(lambda: h.pose('gt') and h.safety and h.safety.level == 0, 120),
                        'simulation not ready')
        client = ActionClient(h.node, NavigateToGoal, '/physica/navigate_to_goal')
        self.assertTrue(client.wait_for_server(timeout_sec=60))
        goal = NavigateToGoal.Goal()
        goal.goal.x, goal.goal.y = GOAL
        goal.tolerance = 0.25
        states = []
        t0 = time.monotonic()
        fut = client.send_goal_async(goal, feedback_callback=lambda f: states.append(f.feedback.state))
        self.assertTrue(h.wait_for(fut.done, 30))
        handle = fut.result()
        self.assertTrue(handle.accepted)
        res_fut = handle.get_result_async()
        self.assertTrue(h.wait_for(res_fut.done, 240), 'navigation timed out')
        result = res_fut.result().result
        elapsed = time.monotonic() - t0
        gt = h.pose('gt')
        err = math.dist(gt[:2], GOAL)
        print(f'[metric] nav_success={result.success} reason="{result.reason}" '
              f'elapsed_s={elapsed:.1f} gt_goal_error_m={err:.3f} states={sorted(set(states))}')
        self.assertTrue(result.success, result.reason)
        self.assertLess(err, 0.45, 'ground truth says the robot is not at the goal')
        self.assertIn('NAVIGATING', states)
