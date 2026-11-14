#!/usr/bin/env python3
# Copyright 2026 Physica contributors. Licensed under the Apache License, Version 2.0.
"""lidar_node: /scan -> ObstacleSummary (minimum distance per sector)."""

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

from physica_interfaces.msg import ObstacleSummary
from physica_perception.geometry import sector_minimums

INF_REPORT = 99.0  # sectors with no return are reported as this distance (float, JSON-safe)


class LidarNode(Node):

    def __init__(self):
        super().__init__('lidar_node')
        self.pub = self.create_publisher(ObstacleSummary, '/physica/perception/obstacles', qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/scan', self._on_scan, qos_profile_sensor_data)

    def _on_scan(self, scan):
        s = sector_minimums(scan.ranges, scan.angle_min, scan.angle_increment, scan.range_min, scan.range_max)
        m = ObstacleSummary()
        m.header = scan.header
        m.min_distance_front = float(min(s['front'], INF_REPORT))
        m.min_distance_left = float(min(s['left'], INF_REPORT))
        m.min_distance_right = float(min(s['right'], INF_REPORT))
        m.min_distance_rear = float(min(s['rear'], INF_REPORT))
        m.closest_bearing_rad = float(s['closest_bearing'])
        m.valid = bool(s['valid'])
        self.pub.publish(m)


def main(args=None):
    rclpy.init(args=args)
    node = LidarNode()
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
