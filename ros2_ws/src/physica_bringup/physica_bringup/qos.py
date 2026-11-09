# Copyright 2026 Physica contributors. Licensed under the Apache License, Version 2.0.
"""QoS profiles from PLAN.md §5. Keep in sync with physica_control/qos.hpp."""

from rclpy.duration import Duration
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy


def command_qos() -> QoSProfile:
    """/physica/cmd/*: reliable, volatile, depth 10, deadline 200 ms."""
    return QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=10,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.VOLATILE,
        deadline=Duration(seconds=0, nanoseconds=200_000_000),
    )
