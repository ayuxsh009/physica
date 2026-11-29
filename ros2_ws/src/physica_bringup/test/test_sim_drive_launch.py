# Copyright 2026 Physica contributors. Licensed under the Apache License, Version 2.0.
"""Gazebo integration test (headless, arena world):

1. Manual commands drive the robot through motion_controller -> safety -> driver -> Gazebo.
2. Wheel odometry agrees with simulator ground truth.
3. The safety layer stops the robot in front of box_1 (centre x=2.0, face at x=1.7) without
   contact, while the operator keeps commanding forward motion.
4. E-stop stops a moving robot; reset restores control.
"""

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

sys.path.insert(0, os.path.dirname(__file__))
from sim_harness import SimHarness  # noqa: E402

from physica_interfaces.msg import SafetyStatus  # noqa: E402
from physica_interfaces.srv import EmergencyStop, ResetRobot, SetControlMode  # noqa: E402


@pytest.mark.launch_test
def generate_test_description():
    sim = os.path.join(get_package_share_directory('physica_bringup'), 'launch', 'sim_robot.launch.py')
    return launch.LaunchDescription([
        launch.actions.IncludeLaunchDescription(
            PythonLaunchDescriptionSource(sim),
            launch_arguments={'world': 'arena', 'headless': 'true', 'camera': 'false'}.items()),
        launch_testing.actions.ReadyToTest(),
    ])


class TestSimDrive(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.h = SimHarness()

    @classmethod
    def tearDownClass(cls):
        cls.h.close()
        rclpy.shutdown()

    def test_drive_odometry_and_obstacle_stop(self):
        h = self.h
        self.assertTrue(h.wait_for(lambda: h.pose('odom') and h.pose('gt') and h.safety, 90),
                        'simulation did not come up (odom / ground truth / safety status)')
        self.assertTrue(h.wait_for(lambda: h.safety.level == SafetyStatus.OK, 30),
                        f'safety not OK: {h.safety.active_violations}')
        self.assertTrue(h.set_mode(SetControlMode.Request.MODE_MANUAL).success)

        # Real-time factor over 3 s of wall time (sim may run slower than real time: R9).
        s0, w0 = h.node.get_clock().now().nanoseconds, time.monotonic()
        time.sleep(3.0)
        rtf = (h.node.get_clock().now().nanoseconds - s0) / 1e9 / (time.monotonic() - w0)
        print(f'[metric] real_time_factor={rtf:.2f}')

        # 1. Rotate in place to ~70 degrees, stop, compare odometry heading to ground truth.
        h.streaming = ('manual', 0.0, 0.6)
        self.assertTrue(h.wait_for(lambda: h.pose('gt')[2] > 1.2, 20), 'robot did not rotate')
        h.stop()
        o, g = h.pose('odom'), h.pose('gt')
        print(f'[metric] after_rotation odom_yaw={o[2]:.3f} gt_yaw={g[2]:.3f}')
        self.assertLess(abs(math.atan2(math.sin(o[2] - g[2]), math.cos(o[2] - g[2]))), 0.15)
        self.assertTrue(h.turn_to(0.0), 'could not turn back to heading 0')

        # 2. Drive forward toward box_1 and keep commanding forward: safety must stop us.
        start = h.pose('gt')
        h.streaming = ('manual', 0.3, 0.0)
        self.assertTrue(h.wait_for(lambda: h.safety.level == SafetyStatus.BLOCKED, 25),
                        'safety never reported BLOCKED')
        time.sleep(3.0)  # still commanding forward
        g, o = h.pose('gt'), h.pose('odom')
        travelled = math.hypot(g[0] - start[0], g[1] - start[1])
        robot_front = g[0] + 0.21
        odom_err = math.hypot(o[0] - g[0], o[1] - g[1])
        print(f'[metric] travelled={travelled:.3f} robot_front_x={robot_front:.3f} '
              f'odom_error_m={odom_err:.4f} min_obstacle={h.safety.min_obstacle_distance:.3f}')
        self.assertGreater(travelled, 1.0, 'robot barely moved')
        self.assertLess(robot_front, 1.7, 'robot front reached the box face (collision)')
        self.assertGreater(robot_front, 1.2, 'stopped much earlier than the configured distance')
        self.assertLess(odom_err, 0.10, 'wheel odometry diverged from ground truth')

        # 3. Reverse is still allowed when blocked in front.
        h.streaming = ('manual', -0.2, 0.0)
        self.assertTrue(h.wait_for(lambda: h.pose('gt')[0] < g[0] - 0.2, 10), 'reverse failed')

        # 4. E-stop while moving.
        x_before = h.pose('gt')[0]
        self.assertTrue(h.call(h.estop_cli, EmergencyStop.Request(reason='sim test')).success)
        time.sleep(1.5)
        x1 = h.pose('gt')[0]
        time.sleep(1.5)
        x2 = h.pose('gt')[0]
        print(f'[metric] estop_coast_m={abs(x1 - x_before):.3f}')
        self.assertLess(abs(x2 - x1), 0.01, 'robot still moving after e-stop')
        self.assertTrue(h.safety.estop_latched)
        h.streaming = None
        self.assertTrue(h.call(h.reset_cli, ResetRobot.Request(clear_estop=True, confirmation='RESET')).success)
        # motion_controller learns about the reset from the (latched) safety status topic; wait for
        # the cleared status like any operator UI would before selecting a mode again.
        self.assertTrue(h.wait_for(lambda: not h.safety.estop_latched, 5), 'e-stop status not cleared')
        time.sleep(0.2)
        self.assertTrue(h.set_mode(SetControlMode.Request.MODE_MANUAL).success)
        h.streaming = ('manual', -0.2, 0.0)
        self.assertTrue(h.wait_for(lambda: h.pose('gt')[0] < x2 - 0.1, 10), 'no control after reset')
        h.stop()
