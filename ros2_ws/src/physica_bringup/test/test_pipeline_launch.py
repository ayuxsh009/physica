# Copyright 2026 Physica contributors. Licensed under the Apache License, Version 2.0.
"""Integration test of the C++ pipeline without a simulator:

    RobotCommand -> motion_controller -> safety_controller -> diff_drive_driver -> wheel cmds

Covers mode arbitration, source rejection, the latched e-stop + reset confirmation and the
command watchdog. LiDAR is disabled (require_scan:=false) because no simulator is running.
"""

import os
import threading
import time
import unittest

import launch
import launch_testing
import launch_testing.actions
import pytest
import rclpy
from ament_index_python.packages import get_package_share_directory
from launch.launch_description_sources import PythonLaunchDescriptionSource
from rclpy.executors import SingleThreadedExecutor
from std_msgs.msg import Float64MultiArray

from physica_bringup.demo_command_publisher import make_command
from physica_bringup.qos import command_qos
from physica_interfaces.msg import RobotCommand, SafetyStatus
from physica_interfaces.srv import EmergencyStop, ResetRobot, SetControlMode


@pytest.mark.launch_test
def generate_test_description():
    robot = os.path.join(get_package_share_directory('physica_bringup'), 'launch', 'robot.launch.py')
    return launch.LaunchDescription([
        launch.actions.IncludeLaunchDescription(
            PythonLaunchDescriptionSource(robot),
            launch_arguments={'use_sim_time': 'false', 'require_scan': 'false'}.items()),
        launch_testing.actions.ReadyToTest(),
    ])


class PipelineHarness:

    def __init__(self):
        self.node = rclpy.create_node('pipeline_test')
        self.wheels = None
        self.wheel_time = 0.0
        self.safety = None
        self.lock = threading.Lock()
        self.node.create_subscription(Float64MultiArray, '/wheel_velocity_controller/commands',
                                      self._on_wheels, 10)
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        self.node.create_subscription(
            SafetyStatus, '/physica/safety/status', self._on_safety,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.pubs = {s: self.node.create_publisher(RobotCommand, f'/physica/cmd/{s}', command_qos())
                     for s in ('manual', 'external')}
        self.mode_cli = self.node.create_client(SetControlMode, '/physica/set_control_mode')
        self.estop_cli = self.node.create_client(EmergencyStop, '/physica/emergency_stop')
        self.reset_cli = self.node.create_client(ResetRobot, '/physica/reset_robot')
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self.next_id = 1
        self.streaming = None
        self.stop = False
        self.thread = threading.Thread(target=self._spin, daemon=True)
        self.thread.start()

    def _spin(self):
        while not self.stop:
            self.executor.spin_once(timeout_sec=0.02)
            if self.streaming:
                src, v, w = self.streaming
                self.send(src, v, w)

    def _on_wheels(self, m):
        with self.lock:
            self.wheels = list(m.data)
            self.wheel_time = time.monotonic()

    def _on_safety(self, m):
        with self.lock:
            self.safety = m

    def send(self, source, v, w):
        src = {'manual': RobotCommand.SOURCE_MANUAL, 'external': RobotCommand.SOURCE_EXTERNAL}[source]
        self.pubs[source].publish(make_command(self.next_id, src, v, w, self.node.get_clock().now(),
                                               time.monotonic_ns()))
        self.next_id += 1

    def call(self, client, req, timeout=10.0):
        assert client.wait_for_service(timeout_sec=timeout), client.srv_name
        fut = client.call_async(req)
        end = time.monotonic() + timeout
        while not fut.done() and time.monotonic() < end:
            time.sleep(0.01)
        assert fut.done(), f'{client.srv_name} timed out'
        return fut.result()

    def wait_wheels(self, pred, timeout=5.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            with self.lock:
                w = self.wheels
            if w is not None and pred(w):
                return w
            time.sleep(0.01)
        return None

    def close(self):
        self.stop = True
        self.thread.join()
        self.node.destroy_node()


def moving(w):
    return abs(w[0]) > 1.0 and abs(w[1]) > 1.0


def stopped(w):
    return abs(w[0]) < 1e-6 and abs(w[1]) < 1e-6


class TestPipeline(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.h = PipelineHarness()

    @classmethod
    def tearDownClass(cls):
        cls.h.close()
        rclpy.shutdown()

    def mode(self, m):
        return self.h.call(self.h.mode_cli, SetControlMode.Request(mode=m))

    def test_full_sequence(self):
        h = self.h
        # 1. IDLE by default: manual commands are ignored.
        self.assertIsNotNone(h.wait_wheels(lambda w: True, timeout=15), 'driver not publishing')
        h.streaming = ('manual', 0.3, 0.0)
        time.sleep(1.0)
        self.assertIsNotNone(h.wait_wheels(stopped, 1.0), 'IDLE mode must not move')

        # 2. MANUAL: robot drives. 0.3 m/s / 0.06 m = 5 rad/s per wheel after ramp-up.
        self.assertTrue(self.mode(SetControlMode.Request.MODE_MANUAL).success)
        w = h.wait_wheels(lambda w: abs(w[0] - 5.0) < 0.05 and abs(w[1] - 5.0) < 0.05, 5.0)
        self.assertIsNotNone(w, f'expected ~5 rad/s, got {h.wheels}')

        # 3. Wrong source: external commands are rejected in MANUAL mode.
        h.streaming = ('external', -0.3, 0.0)
        self.assertIsNotNone(h.wait_wheels(stopped, 3.0), 'ttl expiry should stop the robot')
        time.sleep(0.5)
        self.assertTrue(stopped(h.wheels), 'external source must be ignored in MANUAL mode')

        # 4. Rotation: wheels turn in opposite directions.
        h.streaming = ('manual', 0.0, 1.0)
        w = h.wait_wheels(lambda w: w[0] < -2.0 and w[1] > 2.0, 5.0)
        self.assertIsNotNone(w, f'rotation not seen: {h.wheels}')

        # 5. E-stop: wheels stop although commands keep streaming; latched.
        h.streaming = ('manual', 0.3, 0.0)
        self.assertIsNotNone(h.wait_wheels(moving, 5.0))
        t0 = time.monotonic()
        self.assertTrue(h.call(h.estop_cli, EmergencyStop.Request(reason='test')).success)
        self.assertIsNotNone(h.wait_wheels(stopped, 1.0), 'e-stop did not stop the wheels')
        estop_latency = time.monotonic() - t0
        time.sleep(1.0)
        self.assertTrue(stopped(h.wheels), 'e-stop must stay latched')
        with h.lock:
            self.assertTrue(h.safety.estop_latched)
            self.assertEqual(h.safety.level, SafetyStatus.ESTOP)
        self.assertFalse(self.mode(SetControlMode.Request.MODE_MANUAL).success,
                         'mode change must be refused while e-stop is latched')
        print(f'[metric] estop_to_wheel_zero_s={estop_latency:.4f}')

        # 6. Reset requires the exact confirmation string.
        bad = h.call(h.reset_cli, ResetRobot.Request(clear_estop=True, confirmation='reset'))
        self.assertFalse(bad.success)
        good = h.call(h.reset_cli, ResetRobot.Request(clear_estop=True, confirmation='RESET'))
        self.assertTrue(good.success, good.message)
        time.sleep(1.0)
        self.assertTrue(stopped(h.wheels), 'after reset the mode is IDLE: no motion')

        # 7. Command watchdog: stop streaming -> robot stops within TTL + margin.
        self.assertTrue(self.mode(SetControlMode.Request.MODE_MANUAL).success)
        self.assertIsNotNone(h.wait_wheels(moving, 5.0))
        h.streaming = None
        t0 = time.monotonic()
        self.assertIsNotNone(h.wait_wheels(stopped, 2.0), 'watchdog did not stop the robot')
        print(f'[metric] command_loss_to_stop_s={time.monotonic() - t0:.3f}')

        # 8. Invalid mode rejected.
        self.assertFalse(self.mode(9).success)
