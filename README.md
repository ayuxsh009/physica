# Physica

> Bridging Artificial Intelligence and Physical Robotics through Low-Latency Communication and Autonomous Control.

[![ci](https://github.com/ayuxsh009/physica/actions/workflows/ci.yml/badge.svg)](https://github.com/ayuxsh009/physica/actions/workflows/ci.yml)

A simulated differential-drive robot with a C++ control/safety/networking core, Python
perception and autonomy, a binary TCP/UDP protocol with a Python SDK, a benchmark suite and a
web control center. ROS 2 Jazzy · Gazebo Harmonic · C++17 · Python 3.12 · FastAPI · React.

Every claim below was measured on the development machine (Ryzen 7 4800H, Fedora 44 host,
ROS in an Ubuntu 24.04 container, headless Gazebo). See `docs/BENCHMARKS.md` for the full
benchmark report and `docs/TESTING.md` for what each test proves.

## What it does

| Capability | Evidence |
|---|---|
| Every command (manual, autonomous, external) passes one C++ safety gate | `test_pipeline_launch`, `test_failure_modes_launch` |
| E-stop latched until confirmed reset; e-stop → wheels at zero in ~1 ms | benchmark S6 |
| Obstacle stop: robot halts ~15 cm before a box while still commanded forward | `test_sim_drive_launch` |
| Wheel + gyro odometry: 6–12 mm error after ~20 m (0.415 m wheels-only) | `test_sim_navigation_launch` |
| A* across a warehouse executed by a C++ path follower; ground-truth goal error ≈ 0.20 m | `test_sim_navigation_launch` |
| Replans around an obstacle that is not on the map | `test_sim_avoidance_launch` |
| Finds and follows a coloured target with LiDAR-fused distance | `test_sim_follow_launch` |
| Non-ROS clients over TCP/UDP: RTT ~0.09 ms, frozen client → robot stops, session closed in 2 s | `test_gateway_launch`, S4 |
| Web control center: live map, teleop, missions, metrics, logs | `docs/images/dashboard_*.png` |

![Live Environment](docs/images/dashboard_env.png)

## Quick start

On **Ubuntu 24.04** with ROS 2 Jazzy + Gazebo Harmonic installed (`docs/INSTALLATION.md`):

```bash
scripts/build.sh                                   # colcon build + all tests
source ros2_ws/install/setup.bash
ros2 launch physica_bringup full.launch.py world:=warehouse          # add headless:=true without a display
(cd backend && PHYSICA_BRIDGE=ros python3 -m uvicorn physica_backend.app:app)   # http://localhost:8000
```

On **any other Linux** (e.g. Fedora) everything runs in a container:

```bash
scripts/dev_container.sh                           # once (~3 GB)
scripts/ros_shell.sh scripts/build.sh
scripts/ros_shell.sh ros2 launch physica_bringup full.launch.py world:=warehouse headless:=true
scripts/ros_shell.sh bash -c 'cd backend && PHYSICA_BRIDGE=ros python3 -m uvicorn physica_backend.app:app'
(cd dashboard && npm ci && npm run build)          # host, Node 22; served by the backend
```

Then try `docs/DEMOS.md`.

## Layout

```
ros2_ws/src/
  physica_interfaces/   7 msgs, 3 srvs, 3 actions
  physica_description/  URDF/xacro robot with LiDAR, camera, IMU, ros2_control
  physica_simulation/   4 Gazebo worlds, SDF→map generator, bridge, sim launch
  physica_control/      C++: arbitration, path follower, PID, limits, kinematics, odometry, 50 Hz loop
  physica_safety/       C++: e-stop latch, collision corridor, limits, watchdogs
  physica_perception/   Python: colour CV, YOLOX-Nano ONNX, tracking, LiDAR sectors
  physica_autonomy/     Python: 9-state FSM, A*, replanning, recovery, target following, missions
  physica_network/      C++: TCP/UDP gateway, PHY1 framing + CRC32, sessions
  physica_benchmark/    C++: latency probe, per-process metrics
  physica_bringup/      launch files, parameters, integration tests
sdk/python/             physica_sdk client (no ROS needed) + examples
backend/                FastAPI (REST + WebSocket), rclpy bridge
dashboard/              React/TypeScript/Vite/Tailwind control center
benchmarks/             8-scenario benchmark runner → JSON/CSV/MD/PNG
docs/                   architecture, protocol, installation, testing, demos, learning guide
```

## Documentation

* `PLAN.md` — original plan, roadmap status, risks
* `docs/ARCHITECTURE.md` — the system as built, timing, QoS, deviations from the plan
* `docs/COMMUNICATION_PROTOCOL.md` — wire protocol v1
* `docs/BENCHMARKS.md` — measured performance
* `docs/TESTING.md` — what each test proves, how to run them
* `docs/DEMOS.md` — reproducible demos with measured outcomes
* `docs/LEARNING_GUIDE.md` — the robotics concepts, in code order, with exercises

## Limitations (honest list)

* Simulation only; no real hardware. Not a real-time OS: timings are measured distributions.
* No authentication/encryption on the gateway or the web API — localhost only by default.
* YOLOX-Nano runs (16.6 ms/frame) but its detection quality is unverified: the worlds contain
  no COCO objects. Colour detection is what the demos use.
* No SLAM (maps come from the world files); no frontier exploration.
* CI runs on GitHub-hosted runners only (software rendering); no hardware-in-the-loop tests.
* The dashboard was checked through its API, WebSocket and rendered screenshots, not by a human
  clicking through it.
* The Gazebo GUI was not tested inside the container (headless only).

License: Apache-2.0 (see `LICENSE`).
