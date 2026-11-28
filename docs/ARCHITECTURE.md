# Physica Architecture (as built)

This describes the implemented system. The original design is in `PLAN.md` §2; deviations
are listed at the end.

## Data flow

```mermaid
flowchart LR
    subgraph Gazebo["Gazebo Harmonic (headless or GUI)"]
        BOT[Physica Bot<br/>diff-drive, LiDAR, camera, IMU]
    end
    BOT -- "/scan /imu /camera/* /clock<br/>/ground_truth/odom" --> BR[ros_gz_bridge]
    BOT -- "/joint_states (joint_state_broadcaster)" --> DRV
    DRV -- "/wheel_velocity_controller/commands" --> BOT

    BR --> PER[perception_node<br/>colour CV / YOLOX ONNX<br/>tracker + LiDAR fusion]
    BR --> LID[lidar_node]
    BR -- /scan --> SAF
    BR -- /imu --> DRV
    PER -- /physica/perception/objects --> AUT
    LID -- /physica/perception/obstacles --> API

    AUT[autonomy_node<br/>FSM, A*, recovery,<br/>target following] -- "FollowPath action" --> MC
    AUT -- "/physica/cmd/autonomy" --> MC
    API[FastAPI backend] -- "/physica/cmd/manual" --> MC
    GW[network_gateway<br/>TCP 7400 / UDP] -- "/physica/cmd/external" --> MC
    SDK[Python SDK client] <--> GW

    MC[motion_controller<br/>arbitration, path follower,<br/>accel limits, 50 Hz thread] -- "/physica/cmd_vel/request" --> SAF
    SAF[safety_controller<br/>e-stop latch, limits,<br/>collision corridor, watchdogs] -- "/physica/cmd_vel/safe" --> DRV
    DRV[diff_drive_driver<br/>kinematics, wheel+gyro odometry,<br/>output watchdog] -- "/odom, TF" --> MC
    DRV -- /odom --> AUT
    SAF -- "/physica/safety/status" --> MC
    MC -- /physica/telemetry --> GW
    MC -- /physica/telemetry --> API
    MCOL[metrics_collector] -- /physica/metrics --> API
    MC -- /physica/metrics --> API
    API <-- "REST + WebSocket" --> UI[Control Center<br/>React dashboard]
```

## The safety chain

The single most important property: **every motion command, from every source, passes
through the same two C++ stages before reaching the wheels.**

1. `motion_controller` accepts commands only from the source matching the active control mode
   (`IDLE`, `MANUAL`, `AUTONOMOUS`, `EXTERNAL`; changed only via `/physica/set_control_mode`).
   Each command expires after its TTL (default 0.5 s, max 2 s, measured on arrival with the
   monotonic clock). Output is acceleration-limited.
2. `safety_controller` is the only publisher of `/physica/cmd_vel/safe`. In priority order it
   applies: latched e-stop → reject non-finite input → LiDAR timeout (FAULT, stop) → stale
   request (stop) → speed limits (LIMITED) → obstacle corridor (slow down below 0.9 m, block
   forward/reverse travel at 0.35 m; rotation in place stays allowed).
3. `diff_drive_driver` subscribes only to `/physica/cmd_vel/safe`. If no safe command arrives
   for 0.3 s it commands zero wheel speed on its own (measured: 0.31 s after `safety_controller`
   is killed). It warns if more than one node publishes the safe topic (ROS has no topic
   access control without SROS2, PLAN risk R11).

The e-stop is latched in `safety_controller` and cleared only by `/physica/reset_robot` with the
exact confirmation `"RESET"`. After a reset `motion_controller` returns to `IDLE`, so nothing
moves until an operator selects a mode again. While latched, mode changes are refused.

## Timing and threading

| Component | Execution model | Rate |
|---|---|---|
| motion_controller | dedicated `std::thread`, `steady_clock::sleep_until` (`PeriodicLoop`) | 50 Hz |
| safety_controller | event-driven on each request + 50 Hz watchdog/keep-alive timer | ≤ 50 Hz output |
| diff_drive_driver | event-driven on each safe command + 50 Hz watchdog timer; odometry on `/joint_states` | ~83 Hz odom |
| network_gateway | `poll()` thread for sockets; ROS executor for services; `GatewayCore` under a mutex | 20 Hz session tick |
| autonomy_node | single 10 Hz decision tick; action callbacks wait on events | 10 Hz |
| backend | rclpy `MultiThreadedExecutor` in a thread; asyncio via `call_soon_threadsafe` | WS push 10 Hz |

Safety and driver were made event-driven after the first benchmark showed every stage adding
up to one 20 ms timer period: e-stop → wheel-zero went from ~19 ms to ~1 ms, MOVE → wheel
from one extra period per stage to p50 ≈ 7–10 ms (now dominated by motion_controller's fixed
50 Hz sampling, which is kept deliberately so loop timing stays measurable, PLAN A3).

**Clocks.** All timeouts, TTLs, watchdogs and latency measurements use `CLOCK_MONOTONIC`.
Message stamps use ROS time (simulation time when Gazebo runs). This keeps safety behaviour
independent of the simulator's real-time factor.

## Localisation and frames

`map` = `odom` (static identity transform) = Gazebo world frame. Odometry is initialised at the
known spawn pose from `physica_simulation/config/worlds.yaml`. Heading uses a complementary
blend of wheel odometry and the IMU gyro (`gyro_weight` 0.98); position integrates wheel
travel along that heading. Measured drift: ~1–12 mm over 1.3–20 m in simulation (0.415 m over
20 m before gyro fusion). Ground truth (`/ground_truth/odom`, from Gazebo's OdometryPublisher) is
used **only** to measure error in tests and the dashboard; the robot never uses it.

## Autonomy

* Static map: rasterised from the world SDF by `generate_map.py` (no SLAM).
* Live layer: LiDAR hits within 3 m that are not within 2 cells of static geometry are added as
  dynamic obstacles (expire after 30 s, cleared on recovery).
* Planning: 8-connected A* on a 0.10 m grid (2× down-sampled map), hard inflation 0.30 m, soft
  cost band to 0.60 m, line-of-sight simplification. Python; ~0.6 s for the 20 m warehouse route.
* Execution: path sent to the C++ `motion_controller` via the `FollowPath` action (carrot
  follower with heading PID).
* FSM (9 states): IDLE, PLANNING, NAVIGATING, AVOIDING_OBSTACLE, RECOVERING, SEARCHING,
  TRACKING_TARGET, GOAL_REACHED, EMERGENCY_STOP. Blocked for > 1.5 s or a new obstacle on the
  next 2.5 m of path → stop and replan; planning failure → back up 1.5 s, turn, retry (max 3).
* Target following: rotate to search; track the largest blob of the requested colour with a
  bearing P-controller; approach to 0.9 m using LiDAR-fused distance.

## QoS

| Topic | Reliability | Durability | Depth | Other |
|---|---|---|---|---|
| `/physica/cmd/*` | reliable | volatile | 10 | deadline 200 ms on **both** sides (a publisher without it is incompatible and DDS silently drops everything — found and fixed in Phase 3) |
| `/physica/cmd_vel/request`, `/safe` | reliable | volatile | 1 | newest only |
| `/physica/safety/status`, `/physica/map`, `/physica/autonomy/state`, `/path` | reliable | transient local | 1 | late joiners get current value |
| `/physica/telemetry` | best effort | volatile | 10 | |
| sensors, perception | best effort (SensorDataQoS) | volatile | 5 | |
| `/physica/metrics` | reliable | volatile | 10–50 | |

## Deviations from PLAN.md

| Plan | Built | Why |
|---|---|---|
| Native Ubuntu 24.04 host | Fedora 44 host, ROS 2 Jazzy in an Ubuntu 24.04 podman container | actual machine |
| Wheel odometry only (A7) | wheel + IMU-gyro complementary heading | 20 m drift 0.415 m → 0.012 m; IMU fusion was a listed stretch goal |
| Safety/driver on timers | event-driven + watchdog timers | removes up to 20 ms latency per stage |
| Protocol message list | + `SET_MODE` (13) | external clients must select EXTERNAL mode |
| `PerformanceMetrics` | + `control_loop_jitter_p99_ms`, `control_loop_jitter_max_ms`, `control_loop_overruns` | mean jitter alone hides spikes |
| Wheel collision cylinders | spheres | cylinder rim contact shrank the effective track width by ~12 % in Gazebo |
| Phase 1 `command_monitor` | kept as a diagnostic node | arbitration lives in `motion_controller` |
| Exploration (frontier) in autonomy | not implemented | not in the MVP list; out of time budget |
