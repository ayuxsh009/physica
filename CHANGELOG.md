# Changelog

All notable changes to this project are documented here.
Format: [Keep a Changelog](https://keepachangelog.com/en/1.1.0/). Versioning: [SemVer](https://semver.org/).

## [0.1.0] — 2026-11-29

### Added — Phases 2–8
- Robot model (`physica_description`), 4 Gazebo worlds + SDF→map generator (`physica_simulation`).
- C++ control (`motion_controller`, `diff_drive_driver`; PID, limiter, kinematics, wheel+gyro
  odometry, waypoint follower, arbiter, 50 Hz loop) and safety (`safety_controller`).
- Perception (colour CV, YOLOX-Nano ONNX, tracker, LiDAR fusion) and autonomy (9-state FSM, A*,
  replanning around unmapped obstacles, recovery, target following, missions).
- C++ network gateway (PHY1 framing, CRC32, TCP/UDP, sessions) and Python SDK with examples.
- Benchmark package and 8-scenario runner; `docs/BENCHMARKS.md`.
- FastAPI backend (ROS bridge + fake bridge) and React Control Center dashboard.
- Integration, failure-mode and headless Gazebo tests; GitHub workflow; `scripts/ci_local.sh`.
- Docs: architecture, protocol, testing, demos, learning guide; Apache-2.0 LICENSE.

### Changed / fixed during implementation
- Safety and driver made event-driven (e-stop → wheels 19 ms → 1.5 ms).
- Python nodes on wall time (Gazebo /clock at 250 Hz cost ~1 core per rclpy node).
- Map inflation via `cv2.dilate` (planning 9 s → 3 ms inside the node).
- LiDAR obstacles projected with the pose at scan time; two-hit filter (fixes replan loop).
- Autonomy command QoS now offers the 200 ms deadline (messages were silently dropped).
- Wheel collisions spheres, casters raised 5 mm (simulation contact artefacts).
- `PerformanceMetrics` gained jitter p99/max and overruns; protocol gained `SET_MODE`.

## [Unreleased → 0.1.0 history]

### Added — Phase 1 (Workspace, interfaces, C++ ↔ Python pub/sub), 2026-11-09
- `ros2_ws/src/physica_interfaces`: all 7 messages, 3 services and 3 actions from `PLAN.md` §5.
- `ros2_ws/src/physica_control`: ROS-independent `CommandStats` library (sequence gaps, duplicates, reordering,
  same-host latency) with 8 GoogleTests; `command_monitor` C++ node subscribing to `/physica/cmd/{manual,autonomy,external}`
  with the planned QoS (reliable, depth 10, 200 ms deadline).
- `ros2_ws/src/physica_bringup`: Python `demo_command_publisher`, `phase1_pubsub.launch.py`, pytest unit tests and a
  `launch_testing` integration test proving Python → C++ delivery.
- `scripts/ros_shell.sh` (run anything in a ROS 2 Jazzy container) and `scripts/build.sh` (build + test).
- `.gitignore`, `.clang-format`, `README.md`.

### Changed
- `PLAN.md`: dev host is Fedora 44 → ROS runs in `ros:jazzy-ros-base` container; added risks R14 (disk) and R15 (container GUI).
- `docs/INSTALLATION.md`: added Part F (Fedora / any non-Ubuntu host via podman).

### Added — Phase 0 (Planning and Environment), 2026-11-02
- `PLAN.md`: environment inspection, architecture, package responsibilities, interface contracts, QoS rationale, roadmap, MVP/stretch split, risk register.
- `docs/INSTALLATION.md`: Windows 11 + WSL2 and native Ubuntu 24.04 setup for ROS 2 Jazzy, Gazebo Harmonic, project dependencies and headless mode.
