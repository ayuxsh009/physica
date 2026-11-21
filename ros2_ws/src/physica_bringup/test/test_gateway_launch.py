# Copyright 2026 Physica contributors. Licensed under the Apache License, Version 2.0.
"""End-to-end: Python SDK (TCP/UDP, no ROS) -> C++ network_gateway -> motion_controller ->
safety_controller -> diff_drive_driver. No simulator (require_scan:=false)."""

import os
import sys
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
from launch.launch_description_sources import PythonLaunchDescriptionSource
from rclpy.executors import SingleThreadedExecutor
from std_msgs.msg import Float64MultiArray

HERE = os.path.dirname(os.path.abspath(__file__))
SDK = os.path.abspath(os.path.join(HERE, '..', '..', '..', '..', 'sdk', 'python'))
sys.path.insert(0, SDK)
from physica_sdk import CommandRejected, Mode, PhysicaClient  # noqa: E402

PORT = 7455  # not the default, to avoid clashing with a running stack


@pytest.mark.launch_test
def generate_test_description():
    share = get_package_share_directory('physica_bringup')
    return launch.LaunchDescription([
        launch.actions.IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'robot.launch.py')),
            launch_arguments={'use_sim_time': 'false', 'require_scan': 'false'}.items()),
        launch_ros.actions.Node(package='physica_network', executable='network_gateway', output='screen',
                                parameters=[os.path.join(share, 'config', 'physica.yaml'), {'tcp_port': PORT}]),
        launch_testing.actions.ReadyToTest(),
    ])


class TestGateway(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node('gateway_test')
        cls.wheels = None
        cls.lock = threading.Lock()

        def on_wheels(m):
            with cls.lock:
                cls.wheels = list(m.data)
        cls.node.create_subscription(Float64MultiArray, '/wheel_velocity_controller/commands', on_wheels, 10)
        cls.ex = SingleThreadedExecutor()
        cls.ex.add_node(cls.node)
        cls.spin = threading.Thread(target=cls.ex.spin, daemon=True)
        cls.spin.start()

    @classmethod
    def tearDownClass(cls):
        cls.ex.shutdown()
        cls.node.destroy_node()
        rclpy.shutdown()

    def wait_wheels(self, pred, timeout):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            with self.lock:
                w = self.wheels
            if w is not None and pred(w):
                return True
            time.sleep(0.01)
        return False

    def connect(self, **kw):
        end = time.monotonic() + 20
        while True:
            try:
                return PhysicaClient('127.0.0.1', PORT, **kw)
            except OSError:
                if time.monotonic() > end:
                    raise
                time.sleep(0.5)

    def test_external_control_end_to_end(self):
        moving = lambda w: w[0] > 1.0 and w[1] > 1.0  # noqa: E731
        stopped = lambda w: abs(w[0]) < 1e-9 and abs(w[1]) < 1e-9  # noqa: E731
        c = self.connect(name='e2e')
        # Wait until motion_controller's service is up (gateway NACKs while unavailable).
        end = time.monotonic() + 20
        while True:
            try:
                c.set_mode(Mode.EXTERNAL)
                break
            except CommandRejected:
                if time.monotonic() > end:
                    raise
                time.sleep(0.5)

        rtts = [c.echo() for _ in range(50)]
        rtts.sort()
        print(f'[metric] tcp_echo_rtt_ms median={rtts[25] * 1e3:.3f} max={rtts[-1] * 1e3:.3f}')

        # 1. Drive: wheels follow external commands.
        stop = threading.Event()

        def stream():
            while not stop.is_set():
                c.move(0.3, 0.0, ttl_s=0.3)
                time.sleep(0.05)
        t = threading.Thread(target=stream, daemon=True)
        t.start()
        self.assertTrue(self.wait_wheels(moving, 5.0), f'wheels did not move: {self.wheels}')

        # 2. UDP telemetry arrives.
        self.assertTrue(self._wait(lambda: c.telemetry_count >= 5, 5.0), 'no UDP telemetry')
        tel = c.latest_telemetry()
        self.assertEqual(tel.control_mode, int(Mode.EXTERNAL))
        self.assertEqual(tel.session_id, c.session_id)
        st = c.status()
        self.assertEqual(st.control_mode, int(Mode.EXTERNAL))

        # 3. Frozen client: stop sending MOVE *and* heartbeats without closing the socket.
        #    The arbiter TTL (0.3 s) stops the robot first; the gateway must then time the
        #    session out (2 s) and close it.
        stop.set()
        t.join()
        c.pause_heartbeat(True)
        t0 = time.monotonic()
        self.assertTrue(self.wait_wheels(stopped, 2.0), 'robot kept moving after commands stopped')
        print(f'[metric] frozen_client_stop_s={time.monotonic() - t0:.3f}')
        self.assertTrue(self._wait(lambda: not c.connected, 4.0), 'gateway did not close the stale session')
        print(f'[metric] session_timeout_close_s={time.monotonic() - t0:.3f}')

        # 4. A new client can drive again; network ESTOP latches the stop.
        c2 = self.connect(name='e2e-2')
        c2.set_mode(Mode.EXTERNAL)
        stop.clear()

        def stream2():
            while not stop.is_set():
                try:
                    c2.move(0.3, 0.0, ttl_s=0.3)
                except OSError:
                    return
                time.sleep(0.05)
        t2 = threading.Thread(target=stream2, daemon=True)
        t2.start()
        self.assertTrue(self.wait_wheels(moving, 5.0))
        t0 = time.monotonic()
        c2.estop('test')
        self.assertTrue(self.wait_wheels(stopped, 1.0), 'network ESTOP did not stop the wheels')
        print(f'[metric] network_estop_to_wheel_zero_s={time.monotonic() - t0:.4f}')
        time.sleep(0.5)
        with self.lock:
            self.assertTrue(stopped(self.wheels), 'robot moved while e-stop latched')
        with self.assertRaises(CommandRejected):
            c2.set_mode(Mode.EXTERNAL)  # refused while latched
        stop.set()
        t2.join()
        c2.close()

    def _wait(self, pred, timeout):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if pred():
                return True
            time.sleep(0.02)
        return False
