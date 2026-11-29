# Copyright 2026 Physica contributors. Licensed under the Apache License, Version 2.0.
"""Gazebo integration test (headless, arena): an obstacle that is NOT in the map is spawned on
the straight-line route. The robot must detect it with the LiDAR (dynamic layer), replan
around it and reach the goal without touching it. Judged on ground truth."""

import math
import os
import subprocess
import sys
import time
import unittest

import launch

import launch_testing  # noqa: E402
import launch_testing.actions  # noqa: E402
import pytest  # noqa: E402
import rclpy  # noqa: E402
from ament_index_python.packages import get_package_share_directory  # noqa: E402
from launch.launch_description_sources import PythonLaunchDescriptionSource  # noqa: E402
from rclpy.action import ActionClient  # noqa: E402
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy  # noqa: E402
from std_msgs.msg import String  # noqa: E402

sys.path.insert(0, os.path.dirname(__file__))
from sim_harness import SimHarness  # noqa: E402

from physica_interfaces.action import NavigateToGoal  # noqa: E402

GOAL = (3.6, -1.5)
BOX = (1.8, -0.75)  # on the straight line from (0, 0) to the goal
BOX_HALF = 0.3
BOX_SDF = ('<sdf version="1.9"><model name="unmapped_box"><static>true</static><link name="l">'
           '<collision name="c"><geometry><box><size>0.6 0.6 0.5</size></box></geometry></collision>'
           '<visual name="v"><geometry><box><size>0.6 0.6 0.5</size></box></geometry></visual>'
           '</link></model></sdf>')


@pytest.mark.launch_test
def generate_test_description():
    full = os.path.join(get_package_share_directory('physica_bringup'), 'launch', 'full.launch.py')
    return launch.LaunchDescription([
        launch.actions.IncludeLaunchDescription(
            PythonLaunchDescriptionSource(full),
            launch_arguments={'world': 'arena', 'headless': 'true', 'camera': 'false',
                              'perception': 'false', 'gateway': 'false', 'metrics': 'false'}.items()),
        launch_testing.actions.ReadyToTest(),
    ])


class TestAvoidance(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.h = SimHarness('avoid_test')

    @classmethod
    def tearDownClass(cls):
        cls.h.close()
        rclpy.shutdown()

    def test_replans_around_unmapped_obstacle(self):
        h = self.h
        states = []
        h.node.create_subscription(String, '/physica/autonomy/state', lambda m: states.append(m.data),
                                   QoSProfile(depth=20, reliability=ReliabilityPolicy.RELIABLE,
                                              durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.assertTrue(h.wait_for(lambda: h.pose('gt') and h.safety and h.safety.level == 0, 120))
        env = dict(os.environ)
        domain = env.get('ROS_DOMAIN_ID', '0') or '0'
        if not env.get('GZ_PARTITION') and domain != '0':
            env['GZ_PARTITION'] = f'physica_d{domain}'  # same rule as sim.launch.py
        r = subprocess.run(['ros2', 'run', 'ros_gz_sim', 'create', '-world', 'arena', '-string', BOX_SDF,
                            '-name', 'unmapped_box', '-x', str(BOX[0]), '-y', str(BOX[1]), '-z', '0.25'],
                           capture_output=True, text=True, timeout=60, env=env)
        self.assertEqual(r.returncode, 0, r.stderr)
        time.sleep(2.0)

        client = ActionClient(h.node, NavigateToGoal, '/physica/navigate_to_goal')
        self.assertTrue(client.wait_for_server(timeout_sec=60))
        goal = NavigateToGoal.Goal()
        goal.goal.x, goal.goal.y = GOAL
        goal.tolerance = 0.25
        min_clear = [math.inf]
        fut = client.send_goal_async(goal)
        self.assertTrue(h.wait_for(fut.done, 30))
        self.assertTrue(fut.result().accepted)
        res_fut = fut.result().get_result_async()

        def track():
            g = h.pose('gt')
            # clearance between the robot's centre and the box surface (Chebyshev box distance)
            dx, dy = max(0.0, abs(g[0] - BOX[0]) - BOX_HALF), max(0.0, abs(g[1] - BOX[1]) - BOX_HALF)
            min_clear[0] = min(min_clear[0], math.hypot(dx, dy))
            return res_fut.done()
        self.assertTrue(h.wait_for(track, 180), 'navigation timed out')
        result = res_fut.result().result
        g = h.pose('gt')
        print(f'[metric] avoid_success={result.success} reason="{result.reason}" '
              f'gt_goal_error_m={math.dist(g[:2], GOAL):.3f} min_clearance_to_box_m={min_clear[0]:.3f} '
              f'states={sorted(set(states))}')
        self.assertTrue(result.success, result.reason)
        self.assertLess(math.dist(g[:2], GOAL), 0.45)
        self.assertGreater(min_clear[0], 0.17, 'robot body (half width 0.17 m) touched the unmapped box')
        self.assertTrue({'AVOIDING_OBSTACLE'} & set(states) or {'RECOVERING'} & set(states),
                        'expected the robot to detect the unmapped obstacle and replan')
