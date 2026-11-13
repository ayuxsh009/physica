# Copyright 2026 Physica contributors. Licensed under the Apache License, Version 2.0.
"""Shared helper for simulation launch tests: a background-spun rclpy node that records
odometry, ground truth, safety status and offers command / service helpers."""

import math
import threading
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data

from physica_bringup.demo_command_publisher import make_command
from physica_bringup.qos import command_qos
from physica_interfaces.msg import RobotCommand, RobotTelemetry, SafetyStatus
from physica_interfaces.srv import EmergencyStop, ResetRobot, SetControlMode


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class SimHarness:

    def __init__(self, name='sim_test'):
        self.node = rclpy.create_node(name, parameter_overrides=[
            rclpy.parameter.Parameter('use_sim_time', rclpy.parameter.Parameter.Type.BOOL, True)])
        self.lock = threading.Lock()
        self.odom = self.gt = self.safety = self.telemetry = None
        self.node.create_subscription(Odometry, '/odom', lambda m: self._set('odom', m), 10)
        self.node.create_subscription(Odometry, '/ground_truth/odom', lambda m: self._set('gt', m), 10)
        self.node.create_subscription(RobotTelemetry, '/physica/telemetry',
                                      lambda m: self._set('telemetry', m), qos_profile_sensor_data)
        self.node.create_subscription(
            SafetyStatus, '/physica/safety/status', lambda m: self._set('safety', m),
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.pub = {s: self.node.create_publisher(RobotCommand, f'/physica/cmd/{s}', command_qos())
                    for s in ('manual', 'autonomy', 'external')}
        self.mode_cli = self.node.create_client(SetControlMode, '/physica/set_control_mode')
        self.estop_cli = self.node.create_client(EmergencyStop, '/physica/emergency_stop')
        self.reset_cli = self.node.create_client(ResetRobot, '/physica/reset_robot')
        self.next_id = 1
        self.streaming = None
        self._stop = False
        self.executor = MultiThreadedExecutor(num_threads=2)
        self.executor.add_node(self.node)
        self._spin_thread = threading.Thread(target=self.executor.spin, daemon=True)
        self._spin_thread.start()
        self._stream_thread = threading.Thread(target=self._stream, daemon=True)
        self._stream_thread.start()

    def _set(self, attr, msg):
        with self.lock:
            setattr(self, attr, msg)

    def _stream(self):
        while not self._stop:
            s = self.streaming
            if s:
                self.send(*s)
            time.sleep(0.05)

    def send(self, source, v, w):
        code = {'manual': 0, 'autonomy': 1, 'external': 2}[source]
        self.pub[source].publish(make_command(self.next_id, code, v, w, self.node.get_clock().now(),
                                              time.monotonic_ns()))
        self.next_id += 1

    def call(self, client, req, timeout=15.0):
        assert client.wait_for_service(timeout_sec=timeout), client.srv_name
        fut = client.call_async(req)
        end = time.monotonic() + timeout
        while not fut.done() and time.monotonic() < end:
            time.sleep(0.01)
        assert fut.done(), f'{client.srv_name} timed out'
        return fut.result()

    def set_mode(self, mode):
        return self.call(self.mode_cli, SetControlMode.Request(mode=mode))

    def pose(self, which='odom'):
        with self.lock:
            m = getattr(self, which)
        if m is None:
            return None
        p = m.pose.pose
        return (p.position.x, p.position.y, yaw_of(p.orientation))

    def wait_for(self, pred, timeout):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if pred():
                return True
            time.sleep(0.05)
        return False

    def stop(self, source='manual', settle=1.0):
        """Command zero explicitly (ending the stream would let the last command live for its
        TTL), then wait for the robot to settle."""
        self.streaming = (source, 0.0, 0.0)
        time.sleep(settle)
        self.streaming = None

    def turn_to(self, yaw, tol=0.02, timeout=30.0, source='manual'):
        """Closed-loop turn on ground-truth heading."""
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            err = math.atan2(math.sin(yaw - self.pose('gt')[2]), math.cos(yaw - self.pose('gt')[2]))
            if abs(err) < tol:
                self.stop(source)
                return True
            w = max(-0.5, min(0.5, 1.5 * err))
            if abs(w) < 0.08:
                w = math.copysign(0.08, w)
            self.streaming = (source, 0.0, w)
            time.sleep(0.05)
        self.stop(source)
        return False

    def close(self):
        self._stop = True
        self.streaming = None
        self.executor.shutdown()
        self.node.destroy_node()
