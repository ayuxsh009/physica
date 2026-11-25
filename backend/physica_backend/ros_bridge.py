# Copyright 2026 Physica contributors. Licensed under the Apache License, Version 2.0.
"""rclpy side of the backend (PLAN.md decision A9): a MultiThreadedExecutor spins in a
background thread; callbacks only update BridgeBase state under its lock and hand events to
asyncio via call_soon_threadsafe. Service calls are made from FastAPI's worker threads and
wait on futures with timeouts, so neither side can block the other indefinitely."""

import base64
import math
import threading
import time
from typing import List, Tuple

import numpy as np

from physica_backend.bridge_base import BridgeBase

LOG_LEVELS = {10: 'DEBUG', 20: 'INFO', 30: 'WARN', 40: 'ERROR', 50: 'FATAL'}


def _yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class RosBridge(BridgeBase):
    kind = 'ros'

    def __init__(self, use_sim_time: bool = False):
        super().__init__()
        import rclpy
        from rclpy.action import ActionClient
        from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
        from rclpy.duration import Duration
        from rclpy.executors import MultiThreadedExecutor
        from rclpy.parameter import Parameter
        from rclpy.qos import (DurabilityPolicy, QoSProfile, ReliabilityPolicy,
                               qos_profile_sensor_data)
        from rcl_interfaces.msg import Log
        from nav_msgs.msg import OccupancyGrid, Odometry, Path
        from sensor_msgs.msg import Image, LaserScan
        from std_msgs.msg import String
        from physica_interfaces.action import ExecuteMission, NavigateToGoal
        from physica_interfaces.msg import (DetectedObjectArray, ObstacleSummary, PerformanceMetrics,
                                            RobotCommand, RobotTelemetry, SafetyStatus)
        from physica_interfaces.srv import EmergencyStop, ResetRobot, SetControlMode

        self._m = dict(RobotCommand=RobotCommand, String=String, NavigateToGoal=NavigateToGoal,
                       ExecuteMission=ExecuteMission, EmergencyStop=EmergencyStop, ResetRobot=ResetRobot,
                       SetControlMode=SetControlMode)
        if not rclpy.ok():
            rclpy.init()
        self.rclpy = rclpy
        self.node = rclpy.create_node('physica_backend', parameter_overrides=[
            Parameter('use_sim_time', Parameter.Type.BOOL, use_sim_time)])
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        cb = ReentrantCallbackGroup()
        n = self.node
        n.create_subscription(RobotTelemetry, '/physica/telemetry', self._on_telemetry,
                              QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT), callback_group=cb)
        n.create_subscription(SafetyStatus, '/physica/safety/status', self._on_safety, latched, callback_group=cb)
        n.create_subscription(String, '/physica/autonomy/state', self._on_autonomy_state, latched, callback_group=cb)
        n.create_subscription(DetectedObjectArray, '/physica/perception/objects', self._on_objects,
                              qos_profile_sensor_data, callback_group=cb)
        n.create_subscription(ObstacleSummary, '/physica/perception/obstacles', self._on_obstacles,
                              qos_profile_sensor_data, callback_group=cb)
        n.create_subscription(Path, '/physica/autonomy/path', self._on_path, latched, callback_group=cb)
        n.create_subscription(OccupancyGrid, '/physica/map', self._on_map, latched, callback_group=cb)
        n.create_subscription(LaserScan, '/scan', self._on_scan, qos_profile_sensor_data, callback_group=cb)
        n.create_subscription(Odometry, '/ground_truth/odom', self._on_gt, 10, callback_group=cb)
        n.create_subscription(PerformanceMetrics, '/physica/metrics', self._on_metrics, 50, callback_group=cb)
        n.create_subscription(Log, '/rosout', self._on_rosout,
                              QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE), callback_group=cb)
        n.create_subscription(Image, '/physica/perception/debug_image', self._on_image,
                              qos_profile_sensor_data, callback_group=MutuallyExclusiveCallbackGroup())
        self.cmd_pub = n.create_publisher(RobotCommand, '/physica/cmd/manual', QoSProfile(
            depth=10, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE,
            deadline=Duration(nanoseconds=200_000_000)))
        self.follow_pub = n.create_publisher(String, '/physica/autonomy/follow_target', 10)
        self.mode_cli = n.create_client(SetControlMode, '/physica/set_control_mode', callback_group=cb)
        self.estop_cli = n.create_client(EmergencyStop, '/physica/emergency_stop', callback_group=cb)
        self.reset_cli = n.create_client(ResetRobot, '/physica/reset_robot', callback_group=cb)
        self.nav_cli = ActionClient(n, NavigateToGoal, '/physica/navigate_to_goal',
                                    callback_group=MutuallyExclusiveCallbackGroup())
        self.mission_cli = ActionClient(n, ExecuteMission, '/physica/execute_mission',
                                        callback_group=MutuallyExclusiveCallbackGroup())
        self.goal_handle = None
        self.cmd_id = 0
        self._last_scan_t = 0.0
        self._last_img_t = 0.0
        self.camera_requested_until = 0.0
        self.executor = MultiThreadedExecutor(num_threads=4)
        self.executor.add_node(n)
        self._thread = threading.Thread(target=self.executor.spin, daemon=True, name='ros-spin')

    def start(self):
        self._thread.start()

    def stop(self):
        self.executor.shutdown()
        self.node.destroy_node()
        if self.rclpy.ok():
            self.rclpy.shutdown()

    # ---- subscriptions --------------------------------------------------------------------
    def _touch(self):
        self.state['connected'] = True
        self.state['last_update'] = time.time()

    def _on_telemetry(self, m):
        with self.lock:
            self.state['telemetry'] = {
                'robot_id': m.robot_id, 'sequence': m.sequence, 'x': m.pose.x, 'y': m.pose.y,
                'theta': m.pose.theta, 'linear': m.linear_velocity, 'angular': m.angular_velocity,
                'mode': m.control_mode, 'autonomy_state': m.autonomy_state}
            self._touch()

    def _on_safety(self, m):
        with self.lock:
            self.state['safety'] = {'level': m.level, 'violations': list(m.active_violations),
                                    'min_obstacle': m.min_obstacle_distance, 'estop': m.estop_latched}
            self._touch()

    def _on_autonomy_state(self, m):
        with self.lock:
            self.state['autonomy_state'] = m.data

    def _on_objects(self, m):
        objs = [{'class': o.class_name, 'confidence': o.confidence, 'track_id': o.track_id,
                 'bearing': o.bearing_rad, 'distance': o.distance_m if math.isfinite(o.distance_m) else None,
                 'bbox': [o.bbox.x_offset, o.bbox.y_offset, o.bbox.width, o.bbox.height],
                 'detector': o.detector} for o in m.objects]
        with self.lock:
            self.state['objects'] = objs
            self.state['perception_ms'] = m.processing_time_ms

    def _on_obstacles(self, m):
        with self.lock:
            self.state['obstacles'] = {'front': m.min_distance_front, 'left': m.min_distance_left,
                                       'right': m.min_distance_right, 'rear': m.min_distance_rear}

    def _on_path(self, m):
        with self.lock:
            self.state['path'] = [[p.pose.position.x, p.pose.position.y] for p in m.poses]

    def _on_map(self, m):
        data = np.asarray(m.data, dtype=np.int16)
        cells = np.where(data < 0, 255, np.where(data >= 50, 1, 0)).astype(np.uint8)
        with self.lock:
            self.map = {'width': m.info.width, 'height': m.info.height, 'resolution': m.info.resolution,
                        'origin': [m.info.origin.position.x, m.info.origin.position.y],
                        'encoding': 'base64 uint8 row-major, row 0 = min y; 0 free, 1 occupied, 255 unknown',
                        'data': base64.b64encode(cells.tobytes()).decode()}
            self.map_version += 1

    def _on_scan(self, m):
        now = time.time()
        if now - self._last_scan_t < 0.2:  # 5 Hz is plenty for the 2D view
            return
        self._last_scan_t = now
        with self.lock:
            tel = self.state['telemetry']
        if not tel:
            return
        x0, y0, th = tel['x'], tel['y'], tel['theta']
        lx, ly = x0 + 0.10 * math.cos(th), y0 + 0.10 * math.sin(th)
        pts = []
        for i in range(0, len(m.ranges), 2):
            r = m.ranges[i]
            if math.isfinite(r) and m.range_min <= r <= m.range_max:
                a = th + m.angle_min + i * m.angle_increment
                pts.append([round(lx + r * math.cos(a), 3), round(ly + r * math.sin(a), 3)])
        with self.lock:
            self.state['scan_points'] = pts

    def _on_gt(self, m):
        with self.lock:
            self.state['ground_truth'] = {'x': m.pose.pose.position.x, 'y': m.pose.pose.position.y,
                                          'theta': _yaw(m.pose.pose.orientation)}

    def _on_metrics(self, m):
        self.add_metric(m.node_name, {
            'cpu_percent': m.cpu_percent, 'memory_mb': m.memory_mb,
            'command_latency_ms_mean': m.command_latency_ms_mean, 'command_latency_ms_p99': m.command_latency_ms_p99,
            'throughput_hz': m.message_throughput_hz, 'loop_hz': m.control_loop_frequency_hz,
            'loop_jitter_ms': m.control_loop_jitter_ms, 'loop_jitter_p99_ms': m.control_loop_jitter_p99_ms,
            'loop_jitter_max_ms': m.control_loop_jitter_max_ms, 'loop_overruns': m.control_loop_overruns, 'loop_exec_ms': m.control_loop_exec_time_ms,
            'dropped': m.dropped_messages})

    def _on_rosout(self, m):
        self.add_log(LOG_LEVELS.get(m.level, str(m.level)), m.name, m.msg,
                     m.stamp.sec + m.stamp.nanosec * 1e-9 if m.stamp.sec else None)

    def _on_image(self, m):
        now = time.time()
        if now > self.camera_requested_until or now - self._last_img_t < 0.2:
            return  # only encode while someone is watching, at <= 5 Hz
        self._last_img_t = now
        import cv2
        try:
            buf = np.frombuffer(m.data, np.uint8).reshape(m.height, m.step)[:, :m.width * 3].reshape(m.height, m.width, 3)
            if m.encoding == 'rgb8':
                buf = buf[:, :, ::-1]
            ok, jpg = cv2.imencode('.jpg', buf, [cv2.IMWRITE_JPEG_QUALITY, 70])
            if ok:
                self.camera_jpeg = jpg.tobytes()
        except ValueError:
            pass

    # ---- commands -------------------------------------------------------------------------
    def _call(self, cli, req, timeout=3.0) -> Tuple[bool, object]:
        if not cli.wait_for_service(timeout_sec=1.0):
            return False, f'service {cli.srv_name} unavailable'
        fut = cli.call_async(req)
        done = threading.Event()
        fut.add_done_callback(lambda _: done.set())
        if not done.wait(timeout):
            return False, f'service {cli.srv_name} timed out'
        return True, fut.result()

    def set_mode(self, mode):
        ok, r = self._call(self.mode_cli, self._m['SetControlMode'].Request(mode=mode))
        return (r.success, r.message) if ok else (False, r)

    def velocity(self, linear, angular):
        self.cmd_id += 1
        m = self._m['RobotCommand'](command_id=self.cmd_id, sent_monotonic_ns=time.monotonic_ns(),
                                    source=0, linear_x=float(linear), angular_z=float(angular), ttl_s=0.3)
        m.header.stamp = self.node.get_clock().now().to_msg()
        self.cmd_pub.publish(m)
        return True, 'sent'

    def estop(self, reason):
        ok, r = self._call(self.estop_cli, self._m['EmergencyStop'].Request(reason=f'dashboard: {reason}'))
        return (r.success, r.message) if ok else (False, r)

    def reset(self, confirmation):
        ok, r = self._call(self.reset_cli, self._m['ResetRobot'].Request(clear_estop=True, confirmation=confirmation))
        return (r.success, r.message) if ok else (False, r)

    def _send_goal(self, client, goal, label):
        if not client.wait_for_server(timeout_sec=2.0):
            return False, f'{label} action server unavailable'
        with self.lock:
            self.state['navigation'] = {'active': True, 'goal': label, 'feedback': None, 'result': None}

        def on_feedback(fb):
            f = fb.feedback
            d = {k: getattr(f, k) for k in f.get_fields_and_field_types()}
            with self.lock:
                self.state['navigation']['feedback'] = d

        fut = client.send_goal_async(goal, feedback_callback=on_feedback)
        done = threading.Event()
        fut.add_done_callback(lambda _: done.set())
        if not done.wait(3.0):
            return False, 'goal submission timed out'
        handle = fut.result()
        if not handle.accepted:
            with self.lock:
                self.state['navigation'] = {'active': False, 'goal': label, 'feedback': None,
                                            'result': {'success': False, 'reason': 'rejected'}}
            return False, 'goal rejected (e-stop latched?)'
        self.goal_handle = handle

        def on_result(f):
            r = f.result().result
            res = {k: getattr(r, k) for k in ('success', 'reason', 'completed') if hasattr(r, k)}
            with self.lock:
                self.state['navigation']['active'] = False
                self.state['navigation']['result'] = res
            self.add_log('INFO', 'physica_backend', f'{label} finished: {res}')
        handle.get_result_async().add_done_callback(on_result)
        return True, 'goal accepted'

    def navigate(self, x, y, tolerance):
        g = self._m['NavigateToGoal'].Goal()
        g.goal.x, g.goal.y, g.tolerance = float(x), float(y), float(tolerance)
        return self._send_goal(self.nav_cli, g, f'navigate to ({x:.2f}, {y:.2f})')

    def mission(self, waypoints: List[Tuple[float, float]], loop):
        from geometry_msgs.msg import Pose2D
        g = self._m['ExecuteMission'].Goal(waypoints=[Pose2D(x=float(x), y=float(y)) for x, y in waypoints], loop=loop)
        return self._send_goal(self.mission_cli, g, f'mission ({len(waypoints)} waypoints)')

    def cancel(self):
        h = self.goal_handle
        self.follow_pub.publish(self._m['String'](data='stop'))
        if h is None:
            return True, 'nothing to cancel (follow stopped)'
        h.cancel_goal_async()
        self.goal_handle = None
        return True, 'cancel requested'

    def follow(self, target):
        self.follow_pub.publish(self._m['String'](data=target))
        return True, f'follow "{target}" requested' if target not in ('', 'stop') else 'follow stopped'
