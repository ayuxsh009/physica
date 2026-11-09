#!/usr/bin/env python3
# Copyright 2026 Physica contributors. Licensed under the Apache License, Version 2.0.
"""Phase 1 demo: publish RobotCommand messages from Python for the C++ command_monitor.

Publishes a gentle sinusoidal velocity on /physica/cmd/<source> at a fixed rate. Nothing
is actuated in Phase 1; this exists to prove the Python -> C++ path and interface types.
"""

import math
import time

import rclpy
from rclpy.node import Node
from rclpy.time import Time

from physica_interfaces.msg import RobotCommand

from physica_bringup.qos import command_qos

SOURCES = {
    'manual': RobotCommand.SOURCE_MANUAL,
    'autonomy': RobotCommand.SOURCE_AUTONOMY,
    'external': RobotCommand.SOURCE_EXTERNAL,
}


def make_command(command_id: int, source: int, linear_x: float, angular_z: float,
                 stamp: Time, sent_monotonic_ns: int, ttl_s: float = 0.5,
                 priority: int = 0, frame_id: str = 'base_link') -> RobotCommand:
    """Build a RobotCommand. Pure function, unit-tested without a running ROS graph."""
    if source not in SOURCES.values():
        raise ValueError(f'invalid source {source}')
    if command_id < 0 or sent_monotonic_ns < 0:
        raise ValueError('command_id and sent_monotonic_ns must be non-negative')
    if not 0 <= priority <= 255:
        raise ValueError('priority must be in 0..255')
    msg = RobotCommand()
    msg.header.stamp = stamp.to_msg()
    msg.header.frame_id = frame_id
    msg.command_id = command_id
    msg.sent_monotonic_ns = sent_monotonic_ns
    msg.source = source
    msg.linear_x = float(linear_x)
    msg.angular_z = float(angular_z)
    msg.priority = priority
    msg.ttl_s = float(ttl_s)
    return msg


class DemoCommandPublisher(Node):

    def __init__(self):
        super().__init__('demo_command_publisher')
        rate_hz = self.declare_parameter('rate_hz', 10.0).value
        source_name = self.declare_parameter('source', 'manual').value
        self._max_commands = self.declare_parameter('max_commands', 0).value  # 0 = unlimited
        if source_name not in SOURCES:
            raise ValueError(f"parameter 'source' must be one of {sorted(SOURCES)}")
        if rate_hz <= 0.0:
            raise ValueError("parameter 'rate_hz' must be > 0")

        self._source = SOURCES[source_name]
        self._next_id = 1
        self._t0 = time.monotonic()
        topic = f'/physica/cmd/{source_name}'
        self._pub = self.create_publisher(RobotCommand, topic, command_qos())
        self._timer = self.create_timer(1.0 / rate_hz, self._tick)
        self.get_logger().info(f'publishing RobotCommand on {topic} at {rate_hz:.1f} Hz')

    def _tick(self):
        if self._max_commands and self._next_id > self._max_commands:
            self._timer.cancel()
            self.get_logger().info(f'sent {self._max_commands} commands, stopping')
            return
        t = time.monotonic() - self._t0
        msg = make_command(
            command_id=self._next_id,
            source=self._source,
            linear_x=0.2 * math.sin(0.5 * t),
            angular_z=0.3 * math.cos(0.5 * t),
            stamp=self.get_clock().now(),
            # time.monotonic_ns() reads CLOCK_MONOTONIC on Linux, matching the C++ side.
            sent_monotonic_ns=time.monotonic_ns(),
        )
        self._pub.publish(msg)
        self._next_id += 1


def main(args=None):
    rclpy.init(args=args)
    node = DemoCommandPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
