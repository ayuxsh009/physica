# Copyright 2026 Physica contributors. Licensed under the Apache License, Version 2.0.
"""Failure-mode tests (no simulator; the test publishes a synthetic LiDAR scan):

1. LiDAR stream stops      -> safety FAULT (lidar_timeout) and wheels stop, though commands continue
2. LiDAR stream resumes    -> OK, motion resumes
3. Synthetic obstacle      -> BLOCKED forward, rotation still allowed
4. safety_controller dies  -> diff_drive_driver output watchdog zeroes the wheels
"""

import os
import signal
import subprocess
import threading
import time
import unittest

import launch
import launch_ros.actions
import launch_testing
import launch_testing.actions
import pytest
import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float64MultiArray

from physica_bringup.demo_command_publisher import make_command
from physica_bringup.qos import command_qos
from physica_interfaces.msg import RobotCommand, SafetyStatus
from physica_interfaces.srv import SetControlMode

PARAMS = os.path.join(get_package_share_directory('physica_bringup'), 'config', 'physica.yaml')


@pytest.mark.launch_test
def generate_test_description():
    common = [PARAMS, {'use_sim_time': False}]
    return launch.LaunchDescription([
        launch_ros.actions.Node(package='physica_control', executable='motion_controller', parameters=common),
        launch_ros.actions.Node(package='physica_control', executable='diff_drive_driver', parameters=common),
        launch_testing.actions.ReadyToTest(),
    ])


class TestFailureModes(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node('failure_test')
        cls.lock = threading.Lock()
        cls.wheels, cls.safety = None, None
        cls.scan_enabled, cls.obstacle_front = True, None
        n = cls.node
        n.create_subscription(Float64MultiArray, '/wheel_velocity_controller/commands',
                              lambda m: cls._set('wheels', list(m.data)), 10)
        n.create_subscription(SafetyStatus, '/physica/safety/status', lambda m: cls._set('safety', m),
                              QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                         durability=DurabilityPolicy.TRANSIENT_LOCAL))
        cls.scan_pub = n.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)
        cls.cmd_pub = n.create_publisher(RobotCommand, '/physica/cmd/manual', command_qos())
        cls.mode_cli = n.create_client(SetControlMode, '/physica/set_control_mode')
        cls.cmd = (0.0, 0.0)
        cls.cmd_id = 0
        n.create_timer(0.1, cls._publish_scan)
        n.create_timer(0.05, cls._publish_cmd)
        cls.ex = SingleThreadedExecutor()
        cls.ex.add_node(n)
        threading.Thread(target=cls.ex.spin, daemon=True).start()
        env = dict(os.environ)
        cls.safety_proc = subprocess.Popen(
            ['ros2', 'run', 'physica_safety', 'safety_controller', '--ros-args', '--params-file', PARAMS,
             '-p', 'use_sim_time:=false'], env=env, start_new_session=True)

    @classmethod
    def tearDownClass(cls):
        if cls.safety_proc.poll() is None:
            os.killpg(cls.safety_proc.pid, signal.SIGINT)
            cls.safety_proc.wait(5)
        cls.ex.shutdown()
        cls.node.destroy_node()
        rclpy.shutdown()

    @classmethod
    def _set(cls, k, v):
        with cls.lock:
            setattr(cls, k, v)

    @classmethod
    def _publish_scan(cls):
        if not cls.scan_enabled:
            return
        s = LaserScan()
        s.header.frame_id = 'lidar_link'
        s.header.stamp = cls.node.get_clock().now().to_msg()
        s.angle_min, s.angle_increment, s.range_min, s.range_max = -3.14159, 2 * 3.14159 / 360, 0.12, 12.0
        s.ranges = [5.0] * 360
        if cls.obstacle_front is not None:
            for i in range(175, 186):  # around 0 rad
                s.ranges[i] = cls.obstacle_front
        cls.scan_pub.publish(s)

    @classmethod
    def _publish_cmd(cls):
        cls.cmd_id += 1
        cls.cmd_pub.publish(make_command(cls.cmd_id, 0, cls.cmd[0], cls.cmd[1], cls.node.get_clock().now(),
                                         time.monotonic_ns()))

    def wait(self, pred, timeout):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            with self.lock:
                ok = pred()
            if ok:
                return True
            time.sleep(0.01)
        return False

    def test_failure_modes(self):
        moving = lambda: self.wheels and self.wheels[0] > 1.0 and self.wheels[1] > 1.0  # noqa: E731
        stopped = lambda: self.wheels and self.wheels[0] == 0.0 and self.wheels[1] == 0.0  # noqa: E731
        self.assertTrue(self.wait(lambda: self.safety is not None and self.safety.level == SafetyStatus.OK, 30))
        self.assertTrue(self.mode_cli.wait_for_service(timeout_sec=10))
        fut = self.mode_cli.call_async(SetControlMode.Request(mode=1))
        self.assertTrue(self.wait(fut.done, 5) and fut.result().success)
        type(self).cmd = (0.3, 0.0)
        self.assertTrue(self.wait(moving, 5), f'not moving: {self.wheels}')

        # 1. LiDAR dies.
        type(self).scan_enabled = False
        t0 = time.monotonic()
        self.assertTrue(self.wait(lambda: self.safety.level == SafetyStatus.FAULT, 3))
        self.assertTrue(self.wait(stopped, 1))
        print(f'[metric] lidar_loss_to_stop_s={time.monotonic() - t0:.3f}')
        self.assertIn('lidar_timeout', list(self.safety.active_violations))
        time.sleep(0.5)
        self.assertTrue(stopped(), 'moved without LiDAR')

        # 2. LiDAR back.
        type(self).scan_enabled = True
        self.assertTrue(self.wait(lambda: self.safety.level == SafetyStatus.OK, 3))
        self.assertTrue(self.wait(moving, 5))

        # 3. Obstacle 0.3 m in front of the LiDAR (= 0.4 m from base_link < 0.35? no: 0.40 > 0.35)
        #    -> use 0.2 m (0.30 m from base_link): blocked. Rotation must still work.
        type(self).obstacle_front = 0.2
        self.assertTrue(self.wait(lambda: self.safety.level == SafetyStatus.BLOCKED, 3))
        self.assertTrue(self.wait(stopped, 2))
        type(self).cmd = (0.0, 1.0)
        self.assertTrue(self.wait(lambda: self.wheels[0] < -1.0 and self.wheels[1] > 1.0, 3), 'rotation blocked')
        type(self).obstacle_front = None
        type(self).cmd = (0.3, 0.0)
        self.assertTrue(self.wait(moving, 5))

        # 4. safety_controller crashes: driver must stop on its own (command_timeout_s 0.3).
        os.killpg(self.safety_proc.pid, signal.SIGKILL)
        t0 = time.monotonic()
        self.assertTrue(self.wait(stopped, 1.0), 'driver kept driving without safety_controller')
        print(f'[metric] safety_crash_to_stop_s={time.monotonic() - t0:.3f}')
