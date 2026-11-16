#!/usr/bin/env python3
# Copyright 2026 Physica contributors. Licensed under the Apache License, Version 2.0.
"""autonomy_node: decision layer.

* NavigateToGoal / ExecuteMission action servers
* A* on the static map + live LiDAR obstacle layer, executed by the C++ motion_controller
  through the FollowPath action (PLAN.md decision A5)
* blocked-path detection -> replan; recovery (back up + turn) when planning fails
* colour-target following (SEARCHING / TRACKING_TARGET) via RobotCommand on /physica/cmd/autonomy

All decisions run in one 10 Hz tick on a single thread; action callbacks only hand work to the
tick and wait, so there are no data races between callbacks.
"""

import collections
import math
import os
import threading
import time
from typing import List, Optional, Tuple

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.duration import Duration
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

from physica_autonomy.astar import astar, line_cells, nearest_free, simplify
from physica_autonomy.fsm import Event, State, StateMachine
from physica_autonomy.occupancy import OccupancyMap, scan_to_world_points
from physica_interfaces.action import ExecuteMission, FollowPath, NavigateToGoal
from physica_interfaces.msg import DetectedObjectArray, RobotCommand, SafetyStatus
from physica_interfaces.srv import SetControlMode

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)
# Must match motion_controller's subscription (PLAN.md §5): reliable, depth 10, 200 ms deadline.
# A publisher without the deadline is QoS-incompatible and DDS silently drops everything.
COMMAND_QOS = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.VOLATILE,
                         deadline=Duration(nanoseconds=200_000_000))


class NavJob:
    """One navigation request shared between an action callback and the tick."""

    def __init__(self, goal: Tuple[float, float], tolerance: float):
        self.goal = goal
        self.tolerance = tolerance
        self.done = threading.Event()
        self.success = False
        self.reason = ''
        self.path_length = 0.0
        self.distance_remaining = math.inf
        self.started = time.monotonic()
        self.cancel = False

    def finish(self, success: bool, reason: str):
        if not self.done.is_set():
            self.success, self.reason = success, reason
            self.done.set()


class AutonomyNode(Node):

    def __init__(self):
        super().__init__('autonomy_node')
        p = self.declare_parameter
        world = p('world', 'arena').value
        map_yaml = p('map_yaml', '').value or os.path.join(
            get_package_share_directory('physica_simulation'), 'maps', f'{world}.yaml')
        self.plan_res_factor = int(p('planning_downsample', 2).value)
        self.inflation = float(p('inflation_radius', 0.30).value)
        self.soft_radius = float(p('soft_radius', 0.60).value)
        self.path_speed = float(p('path_max_speed', 0.35).value)
        self.lidar_offset = float(p('lidar_offset_x', 0.10).value)
        self.obstacle_max_age = float(p('obstacle_memory_s', 30.0).value)
        self.blocked_timeout = float(p('blocked_timeout_s', 1.5).value)
        self.max_recoveries = int(p('max_recoveries', 3).value)
        self.auto_mode = bool(p('auto_set_mode', True).value)
        self.follow_stop_distance = float(p('follow_stop_distance', 0.9).value)
        self.target_timeout = float(p('target_timeout_s', 1.5).value)

        self.map = OccupancyMap.from_yaml(map_yaml)
        self.get_logger().info(f'map {map_yaml}: {self.map.shape[1]}x{self.map.shape[0]} @ {self.map.resolution} m')

        self.fsm = StateMachine(self._on_transition)
        self.lock = threading.RLock()
        self.pose: Optional[Tuple[float, float, float]] = None
        self.odom_hist = collections.deque(maxlen=300)  # (stamp_ns, x, y, theta), ~3.6 s at 83 Hz
        self.last_scan_stamp = None
        self.gt_pose: Optional[Tuple[float, float, float]] = None
        self.scan: Optional[LaserScan] = None
        self.safety: Optional[SafetyStatus] = None
        self.objects: Optional[DetectedObjectArray] = None
        self.objects_time = 0.0
        self.job: Optional[NavJob] = None
        self.path: List[Tuple[float, float]] = []
        self.follow_handle = None
        self.follow_result = None    # None | (status, result)
        self.follow_pending = False
        self.blocked_since: Optional[float] = None
        self.recoveries = 0
        self.recovery_phase = None
        self.recovery_start = 0.0
        self.avoid_start = 0.0
        self.target_class = ''
        self.target_last_seen = 0.0
        self.cmd_id = 0
        self.mode_future = None

        cb = ReentrantCallbackGroup()
        tick_cb = MutuallyExclusiveCallbackGroup()
        self.create_subscription(Odometry, '/odom', self._on_odom, 10, callback_group=cb)
        self.create_subscription(Odometry, '/ground_truth/odom', self._on_gt, 10, callback_group=cb)
        self.create_subscription(LaserScan, '/scan', self._on_scan, qos_profile_sensor_data, callback_group=cb)
        self.create_subscription(SafetyStatus, '/physica/safety/status', self._on_safety, LATCHED, callback_group=cb)
        self.create_subscription(DetectedObjectArray, '/physica/perception/objects', self._on_objects,
                                 qos_profile_sensor_data, callback_group=cb)
        self.create_subscription(String, '/physica/autonomy/follow_target', self._on_follow, 10, callback_group=cb)
        self.state_pub = self.create_publisher(String, '/physica/autonomy/state', LATCHED)
        self.map_pub = self.create_publisher(OccupancyGrid, '/physica/map', LATCHED)
        self.path_pub = self.create_publisher(Path, '/physica/autonomy/path', LATCHED)
        self.cmd_pub = self.create_publisher(RobotCommand, '/physica/cmd/autonomy', COMMAND_QOS)
        self.mode_cli = self.create_client(SetControlMode, '/physica/set_control_mode', callback_group=cb)
        self.follow_cli = ActionClient(self, FollowPath, '/physica/follow_path',
                                       callback_group=MutuallyExclusiveCallbackGroup())
        ActionServer(self, NavigateToGoal, '/physica/navigate_to_goal', self._exec_nav,
                     goal_callback=self._accept_goal, cancel_callback=lambda _: CancelResponse.ACCEPT,
                     callback_group=cb)
        ActionServer(self, ExecuteMission, '/physica/execute_mission', self._exec_mission,
                     goal_callback=self._accept_goal, cancel_callback=lambda _: CancelResponse.ACCEPT,
                     callback_group=cb)
        self.create_timer(0.1, self._tick, callback_group=tick_cb)
        self.create_timer(1.0, self._publish_state, callback_group=tick_cb)
        self._publish_map()
        self._publish_state()
        self.get_logger().info('autonomy_node ready')

    # ------------------------------------------------------------------ inputs
    def _on_odom(self, m):
        q = m.pose.pose.orientation
        pose = (m.pose.pose.position.x, m.pose.pose.position.y,
                math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))
        stamp = m.header.stamp.sec * 1_000_000_000 + m.header.stamp.nanosec
        with self.lock:
            self.pose = pose
            self.odom_hist.append((stamp,) + pose)

    def _pose_at(self, stamp_ns):
        """Odometry pose interpolated at a message stamp (None if outside the history)."""
        h = self.odom_hist
        if not h or stamp_ns < h[0][0] or stamp_ns > h[-1][0] + 50_000_000:
            return None
        for i in range(len(h) - 1, 0, -1):
            t0, t1 = h[i - 1][0], h[i][0]
            if t0 <= stamp_ns <= t1 and t1 > t0:
                a = (stamp_ns - t0) / (t1 - t0)
                p0, p1 = h[i - 1], h[i]
                dth = math.atan2(math.sin(p1[3] - p0[3]), math.cos(p1[3] - p0[3]))
                return (p0[1] + a * (p1[1] - p0[1]), p0[2] + a * (p1[2] - p0[2]), p0[3] + a * dth)
        return h[-1][1:]

    def _on_gt(self, m):
        q = m.pose.pose.orientation
        with self.lock:
            self.gt_pose = (m.pose.pose.position.x, m.pose.pose.position.y,
                            math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))

    def _on_scan(self, m):
        with self.lock:
            self.scan = m

    def _on_objects(self, m):
        with self.lock:
            self.objects = m
            self.objects_time = time.monotonic()

    def _on_safety(self, m):
        with self.lock:
            was = self.safety.estop_latched if self.safety else False
            self.safety = m
            if m.estop_latched and not was:
                self.fsm.fire(Event.ESTOP)
                if self.job:
                    self.job.finish(False, 'emergency stop')
                self._cancel_follow()
                self.target_class = ''
            elif was and not m.estop_latched:
                self.fsm.fire(Event.ESTOP_CLEARED)

    def _on_follow(self, m):
        target = m.data.strip().lower()
        with self.lock:
            if not target or target == 'stop':
                self.target_class = ''
                if self.fsm.state in (State.SEARCHING, State.TRACKING_TARGET):
                    self.fsm.fire(Event.CANCEL)
                    self._send_cmd(0.0, 0.0)
                return
            if self.fsm.state == State.EMERGENCY_STOP:
                self.get_logger().warn('follow request ignored: emergency stop latched')
                return
            if self.job:
                self.job.finish(False, 'preempted by target following')
                self.job = None
            self._cancel_follow()
            self.target_class = target
            self._ensure_autonomous_mode()
            self.fsm.fire(Event.FOLLOW_REQUESTED)
            self.get_logger().info(f'following "{target}" target')

    # ------------------------------------------------------------------ actions
    def _accept_goal(self, _goal):
        with self.lock:
            if self.fsm.state == State.EMERGENCY_STOP:
                self.get_logger().warn('goal rejected: emergency stop latched')
                return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _start_job(self, x, y, tol) -> NavJob:
        job = NavJob((x, y), max(tol, 0.1))
        with self.lock:
            if self.job:
                self.job.finish(False, 'preempted by a new goal')
            self._cancel_follow()
            self.target_class = ''
            self.job = job
            self.recoveries = 0
            self._ensure_autonomous_mode()
            self.fsm.fire(Event.GOAL_RECEIVED)
        return job

    def _wait_job(self, job: NavJob, goal_handle, feedback_fn) -> bool:
        while not job.done.wait(0.2):
            if goal_handle.is_cancel_requested:
                with self.lock:
                    job.finish(False, 'canceled')
                    if self.job is job:
                        self.job = None
                        self._cancel_follow()
                        self.fsm.fire(Event.CANCEL)
                return False
            feedback_fn()
        return True

    def _exec_nav(self, goal_handle):
        g = goal_handle.request
        job = self._start_job(g.goal.x, g.goal.y, g.tolerance)
        fb = NavigateToGoal.Feedback()

        def feedback():
            fb.distance_remaining = float(min(job.distance_remaining, 1e6))
            fb.state = self.fsm.state.value
            fb.path_length = float(job.path_length)
            goal_handle.publish_feedback(fb)

        self._wait_job(job, goal_handle, feedback)
        res = NavigateToGoal.Result(success=job.success, reason=job.reason)
        dur = time.monotonic() - job.started
        res.duration.sec, res.duration.nanosec = int(dur), int((dur % 1) * 1e9)
        if goal_handle.is_cancel_requested:
            goal_handle.canceled()
        elif job.success:
            goal_handle.succeed()
        else:
            goal_handle.abort()
        return res

    def _exec_mission(self, goal_handle):
        wps = list(goal_handle.request.waypoints)
        res = ExecuteMission.Result(success=False, completed=0, reason='empty mission')
        if not wps:
            goal_handle.abort()
            return res
        fb = ExecuteMission.Feedback()
        i = 0
        while True:
            job = self._start_job(wps[i].x, wps[i].y, 0.25)

            def feedback(i=i):
                fb.current_index = i
                fb.state = self.fsm.state.value
                goal_handle.publish_feedback(fb)

            self._wait_job(job, goal_handle, feedback)
            if goal_handle.is_cancel_requested:
                res.reason = 'canceled'
                goal_handle.canceled()
                return res
            if not job.success:
                res.reason = f'waypoint {i} failed: {job.reason}'
                goal_handle.abort()
                return res
            res.completed += 1
            i += 1
            if i == len(wps):
                if not goal_handle.request.loop:
                    break
                i = 0
        res.success, res.reason = True, f'{res.completed} waypoints reached'
        goal_handle.succeed()
        return res

    # ------------------------------------------------------------------ helpers
    def _ensure_autonomous_mode(self):
        if not self.auto_mode or not self.mode_cli.service_is_ready():
            return
        self.mode_future = self.mode_cli.call_async(
            SetControlMode.Request(mode=SetControlMode.Request.MODE_AUTONOMOUS))

    def _send_cmd(self, v, w, ttl=0.4):
        self.cmd_id += 1
        m = RobotCommand()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = 'base_link'
        m.command_id = self.cmd_id
        m.sent_monotonic_ns = time.monotonic_ns()
        m.source = RobotCommand.SOURCE_AUTONOMY
        m.linear_x, m.angular_z, m.ttl_s = float(v), float(w), float(ttl)
        self.cmd_pub.publish(m)

    def _on_transition(self, prev, event, nxt):
        self.get_logger().info(f'{prev.value} --{event.value}--> {nxt.value}')
        self.state_pub.publish(String(data=nxt.value))

    def _publish_state(self):
        self.state_pub.publish(String(data=self.fsm.state.value))

    def _publish_map(self):
        m = OccupancyGrid()
        m.header.frame_id = 'map'
        m.header.stamp = self.get_clock().now().to_msg()
        m.info.resolution = self.map.resolution
        m.info.height, m.info.width = self.map.shape
        m.info.origin.position.x, m.info.origin.position.y = self.map.origin
        m.info.origin.orientation.w = 1.0
        m.data = np.where(self.map.static, 100, 0).astype(np.int8).ravel().tolist()
        self.map_pub.publish(m)

    def _update_dynamic_obstacles(self, now):
        if self.scan is None or self.pose is None:
            return
        s = self.scan
        stamp = s.header.stamp.sec * 1_000_000_000 + s.header.stamp.nanosec
        if stamp == self.last_scan_stamp:
            return  # each scan is integrated once (hit counting)
        # Project with the pose *at scan time*: using the latest pose misplaces walls by
        # ~0.15 m at 3 m during turns and creates phantom obstacles (observed in Phase 6).
        pose = self._pose_at(stamp)
        if pose is None:
            return
        self.last_scan_stamp = stamp
        pts = scan_to_world_points(s.ranges, s.angle_min, s.angle_increment, s.range_min, s.range_max,
                                   pose, self.lidar_offset, max_range=3.0)
        self.map.add_obstacle_points(pts, now)
        self.map.expire_dynamic(now, self.obstacle_max_age)

    def _plan(self) -> Optional[List[Tuple[float, float]]]:
        t0 = time.perf_counter()
        coarse = self.map.downsample(self.plan_res_factor)
        cost = coarse.cost_grid(self.inflation, self.soft_radius)
        start = nearest_free(cost, coarse.world_to_cell(*self.pose[:2]), 10)
        goal = nearest_free(cost, coarse.world_to_cell(*self.job.goal), 6)
        if start is None or goal is None:
            return None
        t1 = time.perf_counter()
        cells = astar(cost, start, goal)
        t2 = time.perf_counter()
        if cells is None:
            return None
        cells = simplify(cost, cells)
        pts = [coarse.cell_to_world(r, c) for r, c in cells]
        # Use the exact goal unless it lies inside the inflated obstacle zone.
        if math.isfinite(cost[coarse.world_to_cell(*self.job.goal)]):
            pts[-1] = self.job.goal
        t3 = time.perf_counter()
        self.get_logger().info(f'A*: {len(pts)} waypoints, total {(t3 - t0) * 1e3:.0f} ms '
                               f'(grid {(t1 - t0) * 1e3:.0f}, search {(t2 - t1) * 1e3:.0f}, '
                               f'simplify {(t3 - t2) * 1e3:.0f})')
        return pts

    def _send_follow(self, pts):
        path = Path()
        path.header.frame_id = 'map'
        path.header.stamp = self.get_clock().now().to_msg()
        for x, y in pts:
            ps = PoseStamped()
            ps.header = path.header
            ps.pose.position.x, ps.pose.position.y = x, y
            ps.pose.orientation.w = 1.0
            path.poses.append(ps)
        self.path_pub.publish(path)
        self.follow_result = None
        self.follow_pending = True
        fut = self.follow_cli.send_goal_async(FollowPath.Goal(path=path, max_speed=self.path_speed))
        fut.add_done_callback(self._on_follow_accepted)

    def _on_follow_accepted(self, fut):
        handle = fut.result()
        with self.lock:
            self.follow_pending = False
            if not handle.accepted:
                self.follow_result = (GoalStatus.STATUS_ABORTED, None)
                return
            self.follow_handle = handle
        handle.get_result_async().add_done_callback(lambda f, h=handle: self._on_follow_done(h, f))

    def _on_follow_done(self, handle, fut):
        with self.lock:
            if handle is self.follow_handle:
                r = fut.result()
                self.follow_result = (r.status, r.result)
                self.follow_handle = None

    def _cancel_follow(self):
        if self.follow_handle is not None:
            self.follow_handle.cancel_goal_async()
            self.follow_handle = None
        self.follow_result = None

    def _path_blocked(self) -> bool:
        """True if the next 2.5 m of the path pass within the robot radius of a newly seen
        (dynamic) obstacle."""
        if not self.path or self.pose is None or not self.map.dynamic.any():
            return False
        from physica_autonomy.occupancy import dilate
        dyn = dilate(self.map.dynamic, int(math.ceil(self.inflation * 0.8 / self.map.resolution)))
        k = min(range(len(self.path)), key=lambda i: math.dist(self.path[i], self.pose[:2]))
        pts = [self.pose[:2]] + self.path[k:]
        travelled = 0.0
        for a, b in zip(pts, pts[1:]):
            for r, c in line_cells(self.map.world_to_cell(*a), self.map.world_to_cell(*b))[3:]:
                if self.map.in_bounds(r, c) and dyn[r, c]:
                    return True
            travelled += math.dist(a, b)
            if travelled > 2.5:
                break
        return False

    # ------------------------------------------------------------------ tick
    def _tick(self):
        with self.lock:
            now = time.monotonic()
            st = self.fsm.state
            if self.pose is None:
                return
            if st in (State.PLANNING, State.NAVIGATING, State.AVOIDING_OBSTACLE):
                self._update_dynamic_obstacles(now)
            if st == State.PLANNING:
                self._tick_planning()
            elif st == State.NAVIGATING:
                self._tick_navigating(now)
            elif st == State.AVOIDING_OBSTACLE:
                if now - self.avoid_start > 1.0:  # let the robot stop and the scan settle
                    self.fsm.fire(Event.CLEARED)
            elif st == State.RECOVERING:
                self._tick_recovering(now)
            elif st == State.SEARCHING:
                self._tick_searching(now)
            elif st == State.TRACKING_TARGET:
                self._tick_tracking(now)

    def _tick_planning(self):
        if self.job is None:
            self.fsm.fire(Event.CANCEL)
            return
        if math.dist(self.pose[:2], self.job.goal) <= self.job.tolerance:
            self.path = []
            self.fsm.fire(Event.PLAN_OK)
            self.follow_result = (GoalStatus.STATUS_SUCCEEDED, None)
            return
        pts = self._plan()
        if pts is None:
            self.get_logger().warn('no path to goal')
            self.fsm.fire(Event.PLAN_FAILED)
            self.recovery_phase = None
            return
        self.path = pts
        self.job.path_length = sum(math.dist(a, b) for a, b in zip([self.pose[:2]] + pts, pts))
        if not self.follow_cli.server_is_ready():
            self.job.finish(False, 'motion_controller FollowPath server not available')
            self.fsm.fire(Event.CANCEL)
            return
        self._send_follow(pts)
        self.blocked_since = None
        self.fsm.fire(Event.PLAN_OK)

    def _tick_navigating(self, now):
        job = self.job
        if job is None:
            self._cancel_follow()
            self.fsm.fire(Event.CANCEL)
            return
        job.distance_remaining = math.dist(self.pose[:2], job.goal)
        if self.follow_result is not None:
            status, _ = self.follow_result
            self.follow_result = None
            if status == GoalStatus.STATUS_SUCCEEDED and job.distance_remaining <= job.tolerance + 0.1:
                self.fsm.fire(Event.PATH_DONE)
                err = ''
                if self.gt_pose:
                    err = (f'; odom error {math.dist(self.pose[:2], self.gt_pose[:2]):.3f} m, '
                           f'true distance to goal {math.dist(self.gt_pose[:2], job.goal):.3f} m')
                job.finish(True, f'goal reached{err}')
                self.get_logger().info(f'goal reached{err}')
                self.job = None
                self.path = []
            elif status == GoalStatus.STATUS_SUCCEEDED:
                self.fsm.fire(Event.PATH_BLOCKED)  # path ended short: replan from here
                self.avoid_start = now
            else:
                self.fsm.fire(Event.PATH_FAILED)
                self.recovery_phase = None
            return
        blocked = (self.safety is not None and self.safety.level == SafetyStatus.BLOCKED)
        if blocked:
            self.blocked_since = self.blocked_since or now
        else:
            self.blocked_since = None
        if (self.blocked_since and now - self.blocked_since > self.blocked_timeout) or \
                (not self.follow_pending and self._path_blocked()):
            self.get_logger().info('path blocked: stopping to replan')
            self._cancel_follow()
            self.fsm.fire(Event.PATH_BLOCKED)
            self.avoid_start = now

    def _tick_recovering(self, now):
        if self.job is None:
            self.fsm.fire(Event.CANCEL)
            return
        if self.recovery_phase is None:
            self.recoveries += 1
            if self.recoveries > self.max_recoveries:
                self._send_cmd(0.0, 0.0)
                self.job.finish(False, f'no path after {self.max_recoveries} recoveries')
                self.job = None
                self.fsm.fire(Event.RECOVERY_FAILED)
                return
            self.get_logger().info(f'recovery {self.recoveries}/{self.max_recoveries}: back up and turn')
            self._cancel_follow()
            self.recovery_phase, self.recovery_start = 'backup', now
        elapsed = now - self.recovery_start
        rear_clear = self.safety is None or 'obstacle_rear_blocked' not in self.safety.active_violations
        if self.recovery_phase == 'backup':
            self._send_cmd(-0.12 if rear_clear else 0.0, 0.0)
            if elapsed > 1.5:
                self.recovery_phase, self.recovery_start = 'turn', now
        elif self.recovery_phase == 'turn':
            self._send_cmd(0.0, 0.8)
            if elapsed > 1.5:
                self._send_cmd(0.0, 0.0)
                self.recovery_phase = None
                self.map.clear_dynamic()  # forget stale obstacles, re-observe
                self._update_dynamic_obstacles(now)
                self.fsm.fire(Event.RECOVERY_DONE)

    def _best_target(self):
        if self.objects is None or time.monotonic() - self.objects_time > 0.5:
            return None
        cands = [o for o in self.objects.objects if o.class_name == self.target_class]
        if not cands:
            return None
        return max(cands, key=lambda o: o.bbox.width * o.bbox.height)

    def _tick_searching(self, now):
        if self._best_target() is not None:
            self.target_last_seen = now
            self.fsm.fire(Event.TARGET_SEEN)
            return
        self._send_cmd(0.0, 0.45)  # rotate in place to scan the room

    def _tick_tracking(self, now):
        o = self._best_target()
        if o is None:
            if now - self.target_last_seen > self.target_timeout:
                self._send_cmd(0.0, 0.0)
                self.fsm.fire(Event.TARGET_LOST)
            else:
                self._send_cmd(0.0, 0.0)
            return
        self.target_last_seen = now
        w = max(-1.0, min(1.0, 1.8 * o.bearing_rad))
        if math.isfinite(o.distance_m):
            v = max(0.0, min(0.3, 0.5 * (o.distance_m - self.follow_stop_distance)))
        else:
            v = 0.15
        if abs(o.bearing_rad) > 0.35:
            v *= 0.3
        self._send_cmd(v, w)


def main(args=None):
    rclpy.init(args=args)
    node = AutonomyNode()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
