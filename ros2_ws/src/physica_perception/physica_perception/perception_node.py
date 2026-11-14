#!/usr/bin/env python3
# Copyright 2026 Physica contributors. Licensed under the Apache License, Version 2.0.
"""perception_node: camera detections (classical colour CV and/or YOLOX-Nano ONNX), tracked
over time, with bearing from the camera intrinsics and distance fused from the LiDAR."""

import math
import threading
import time

import cv2
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, LaserScan

from physica_interfaces.msg import DetectedObject, DetectedObjectArray
from physica_perception.color_detector import detect_blobs
from physica_perception.geometry import pixel_to_bearing, range_at_bearing
from physica_perception.image_utils import bgr_to_image, image_to_bgr
from physica_perception.onnx_detector import OnnxDetector
from physica_perception.tracker import CentroidTracker


class PerceptionNode(Node):

    def __init__(self):
        super().__init__('perception_node')
        self.mode = self.declare_parameter('detector', 'classical').value  # classical|onnx|both
        self.min_area = float(self.declare_parameter('min_area', 40.0).value)
        rate = float(self.declare_parameter('rate_hz', 10.0).value)
        self.publish_debug = bool(self.declare_parameter('publish_debug_image', True).value)
        model = self.declare_parameter('model_path', '').value
        self.onnx = None
        if self.mode in ('onnx', 'both'):
            self.onnx = OnnxDetector(model, score_thr=float(self.declare_parameter('score_threshold', 0.35).value))
            if not self.onnx.available:
                self.get_logger().warn(f'ONNX detector unavailable ({self.onnx.error}); using classical only')
                self.mode = 'classical'

        self.tracker = CentroidTracker()
        self.lock = threading.Lock()
        self.image = None
        self.fx = self.cx = None
        self.scan = None
        self.create_subscription(Image, '/camera/image_raw', self._on_image, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, '/camera/camera_info', self._on_info, qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/scan', self._on_scan, qos_profile_sensor_data)
        self.pub = self.create_publisher(DetectedObjectArray, '/physica/perception/objects', qos_profile_sensor_data)
        self.debug_pub = self.create_publisher(Image, '/physica/perception/debug_image', qos_profile_sensor_data)
        self.create_timer(1.0 / rate, self._process)
        self.get_logger().info(f'perception_node ready (detector={self.mode})')

    def _on_image(self, msg):
        with self.lock:
            self.image = msg

    def _on_info(self, msg):
        if msg.k[0] > 0:
            self.fx, self.cx = msg.k[0], msg.k[2]

    def _on_scan(self, msg):
        with self.lock:
            self.scan = msg

    def _process(self):
        with self.lock:
            msg, scan = self.image, self.scan
            self.image = None
        if msg is None:
            return
        t0 = time.perf_counter()
        try:
            bgr = image_to_bgr(msg)
        except ValueError as e:
            self.get_logger().error(str(e), throttle_duration_sec=5.0)
            return
        fx = self.fx if self.fx else msg.width / (2 * math.tan(1.047 / 2))
        cx = self.cx if self.cx else msg.width / 2

        raw = []  # (class, score, x, y, w, h, detector)
        if self.mode in ('classical', 'both'):
            for b in detect_blobs(bgr, min_area=self.min_area):
                raw.append((b.class_name, 1.0, b.x, b.y, b.w, b.h, 'classical'))
        if self.mode in ('onnx', 'both') and self.onnx is not None:
            for d in self.onnx.detect(bgr):
                raw.append((d.class_name, d.score, int(d.x1), int(d.y1),
                            int(d.x2 - d.x1), int(d.y2 - d.y1), 'onnx:yolox_nano'))

        ids = self.tracker.update([(r[0], r[2] + r[4] / 2, r[3] + r[5] / 2) for r in raw])
        out = DetectedObjectArray()
        out.header = msg.header
        for (cls, score, x, y, w, h, det), tid in zip(raw, ids):
            o = DetectedObject()
            o.class_name, o.confidence, o.track_id, o.detector = cls, float(score), int(tid), det
            o.bbox.x_offset, o.bbox.y_offset = max(0, int(x)), max(0, int(y))
            o.bbox.width, o.bbox.height = int(w), int(h)
            o.centroid_px.x, o.centroid_px.y = x + w / 2.0, y + h / 2.0
            o.bearing_rad = float(pixel_to_bearing(o.centroid_px.x, fx, cx))
            dist = None
            if scan is not None:
                dist = range_at_bearing(scan.ranges, scan.angle_min, scan.angle_increment,
                                        o.bearing_rad, 0.04, scan.range_min, scan.range_max)
            o.distance_m = float(dist) if dist is not None else math.nan
            out.objects.append(o)
        out.processing_time_ms = (time.perf_counter() - t0) * 1e3
        self.pub.publish(out)

        if self.publish_debug and self.debug_pub.get_subscription_count() > 0:
            for o in out.objects:
                p1 = (o.bbox.x_offset, o.bbox.y_offset)
                p2 = (o.bbox.x_offset + o.bbox.width, o.bbox.y_offset + o.bbox.height)
                cv2.rectangle(bgr, p1, p2, (0, 255, 255), 1)
                label = f'{o.class_name}#{o.track_id}'
                if math.isfinite(o.distance_m):
                    label += f' {o.distance_m:.1f}m'
                cv2.putText(bgr, label, (p1[0], max(10, p1[1] - 3)), cv2.FONT_HERSHEY_SIMPLEX,
                            0.35, (0, 255, 255), 1)
            self.debug_pub.publish(bgr_to_image(bgr, msg.header))


def main(args=None):
    rclpy.init(args=args)
    node = PerceptionNode()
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
