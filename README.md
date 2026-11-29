# Physica

> Bridging Artificial Intelligence and Physical Robotics through Low-Latency Communication and Autonomous Control.

[![ci](https://github.com/ayuxsh009/physica/actions/workflows/ci.yml/badge.svg)](https://github.com/ayuxsh009/physica/actions/workflows/ci.yml)
![ROS 2 Jazzy](https://img.shields.io/badge/ROS%202-Jazzy-22314E)
![Gazebo Harmonic](https://img.shields.io/badge/Gazebo-Harmonic-orange)
![C++17](https://img.shields.io/badge/C%2B%2B-17-blue)
![Python 3.12](https://img.shields.io/badge/Python-3.12-3776AB)
![License](https://img.shields.io/badge/license-Apache--2.0-green)

Physica is a complete software stack for an autonomous mobile robot: perception, decision
making, motion control, a hard safety layer, a low-latency network protocol, a web control
center and a benchmark suite. It runs against a simulated differential-drive robot in Gazebo
and is built so that every link from *sensor* to *wheel* is tested and measured.

![Autonomous navigation across the warehouse, seen in the Control Center](docs/images/warehouse_nav_env.png)

---

## Table of contents

1. [What it is for](#what-it-is-for)
2. [Screenshots](#screenshots)
3. [Features](#features)
4. [Architecture](#architecture)
5. [Measured performance](#measured-performance)
6. [Requirements](#requirements)
7. [Installation](#installation)
8. [Running](#running)
9. [Using the Control Center](#using-the-control-center)
10. [Command-line usage](#command-line-usage)
11. [Python SDK (no ROS needed)](#python-sdk-no-ros-needed)
12. [Testing](#testing)
13. [Benchmarks](#benchmarks)
14. [Configuration](#configuration)
15. [Project structure](#project-structure)
16. [ROS interfaces](#ros-interfaces)
17. [Troubleshooting](#troubleshooting)
18. [Limitations and roadmap](#limitations-and-roadmap)
19. [Documentation](#documentation)
20. [License](#license)

---

## What it is for

* **Reference implementation** of an AI-driven robot: how perception, planning, control,
  safety and networking fit together in ROS 2, with real tests instead of slideware.
* **Safe autonomy**: manual, autonomous and external commands all pass through the same C++
  safety gate. Nothing reaches the wheels any other way.
* **Low-latency control**: the command path is instrumented end to end; the e-stop reaches the
  wheels in about 1.5 ms.
* **Learning**: `docs/LEARNING_GUIDE.md` walks through the concepts in code order, with
  exercises and the real bugs found while building it.
* **Path to hardware**: control and safety are simulator-independent C++ libraries; a physical
  robot needs a new driver node, not a rewrite.

## Screenshots

All screenshots are from the real stack: Gazebo (headless) → ROS 2 nodes → FastAPI → browser.

### Autonomous navigation (warehouse)
The A* plan (cyan) runs through the aisles; LiDAR returns (red dots) line up with the shelves;
the robot's own odometry estimate and the simulator's ground truth overlap.

| Live map | Overview |
|---|---|
| ![navigation map](docs/images/warehouse_nav_env.png) | ![navigation overview](docs/images/warehouse_nav_overview.png) |

### Following a coloured target (arena)
The camera detector finds the red cylinder (1.6 ms/frame) and fuses its distance from the
LiDAR; the robot searches, then tracks and approaches it.

| Camera + controls | Detection on the map |
|---|---|
| ![follow red camera](docs/images/follow_red_control.png) | ![follow red map](docs/images/follow_red_env.png) |

### Safety layer
Left: driving straight at an obstacle in manual mode — the safety controller holds the robot
0.34 m away (`obstacle_front_blocked`) while the operator keeps pressing forward. Right: the
latched emergency stop; nothing moves until someone types `RESET`.

| Obstacle blocked | Emergency stop latched |
|---|---|
| ![blocked](docs/images/safety_blocked_overview.png) | ![estop](docs/images/estop_overview.png) |

### Performance, logs and architecture

| Performance | Logs |
|---|---|
| ![performance](docs/images/warehouse_nav_perf.png) | ![logs](docs/images/estop_logs.png) |

| Robot control (idle) | Architecture page |
|---|---|
| ![control](docs/images/dashboard_control.png) | ![architecture](docs/images/dashboard_arch.png) |

Benchmark plots are in [`docs/BENCHMARKS.md`](docs/BENCHMARKS.md).

## Features

### Robot and simulation
* Differential-drive robot (URDF/xacro): 360° LiDAR (10 Hz), RGB camera (320×240, 10 Hz), IMU
  (50 Hz), driven through `ros2_control`.
* Four Gazebo Harmonic worlds: **arena**, **warehouse**, **obstacle_course**, **object_tracking**
  (moving target).
* Occupancy maps generated directly from the world files.
* Simulator ground truth is published separately and used **only** to measure error.

### Control (C++)
* Mode-based arbitration: `IDLE`, `MANUAL`, `AUTONOMOUS`, `EXTERNAL`. Only the active source is
  obeyed; commands expire after a TTL.
* 50 Hz control loop on a dedicated thread (`sleep_until`), jitter measured and published.
* Carrot path follower with heading PID, acceleration/deceleration limits, curvature-preserving
  wheel saturation.
* Wheel odometry with IMU-gyro heading fusion (≈ 1 cm error after 20 m in simulation).

### Safety (C++)
* Single gate between "requested" and "actuated" velocity.
* Speed limits, slow-down zone (< 0.9 m) and stop zone (0.35 m) in a travel corridor; rotating
  and reversing remain possible when blocked.
* Latched emergency stop, cleared only with the confirmation string `RESET`.
* Watchdogs: LiDAR loss → FAULT and stop; stale commands → stop; safety node crash → the wheel
  driver stops on its own after 0.3 s.

### Perception and autonomy (Python)
* Colour-blob detection (HSV), multi-object tracking, bearing from camera intrinsics, distance
  fused from LiDAR.
* Optional YOLOX-Nano detector via ONNX Runtime (CPU).
* A* planner on an inflated occupancy grid (0.1 m), path simplification.
* 9-state finite-state machine: navigation, re-planning around obstacles **not on the map**,
  recovery behaviour, colour-target following, multi-waypoint missions.

### Networking
* Binary protocol `PHY1`: length-prefixed frames with CRC32, over TCP (commands) and UDP
  (telemetry). Sessions, heartbeats, rate limiting, ACK/NACK.
* C++ gateway (`poll()`-based server) and a dependency-free Python SDK.
* Frozen or disconnected clients are detected; the robot is stopped automatically.

### Control Center (web)
* FastAPI backend (REST + WebSocket) bridged to ROS 2.
* React + TypeScript dashboard: live 2D map with LiDAR, path and robot; click-to-navigate and
  missions; hold-to-drive teleoperation (WASD); global E-STOP; camera view; performance charts;
  live logs; architecture page.

### Quality
* 172 automated ROS tests (GoogleTest, pytest, launch_testing) including headless Gazebo
  integration and failure-mode tests; SDK and backend test suites.
* GitHub Actions CI (Ubuntu 24.04, headless Gazebo) and an equivalent local CI script.
* 8-scenario benchmark suite producing JSON, CSV, Markdown and plots.

## Architecture

```mermaid
flowchart LR
    GZ["Gazebo Harmonic<br/>robot + sensors"] -- "/scan /imu /camera" --> PER[perception_node<br/>lidar_node]
    GZ -- "/joint_states" --> DRV
    PER -- objects --> AUT[autonomy_node<br/>FSM · A* · follow]
    AUT -- "FollowPath action /<br/>cmd/autonomy" --> MC
    UI[Control Center] <--> API[FastAPI backend]
    API -- cmd/manual --> MC
    SDK[Python SDK] <-- "TCP 7400 / UDP" --> GW[network_gateway]
    GW -- cmd/external --> MC
    MC[motion_controller<br/>arbitration · path follower<br/>50 Hz loop] -- cmd_vel/request --> SAF
    GZ -- /scan --> SAF
    SAF[safety_controller<br/>e-stop · limits · corridor] -- cmd_vel/safe --> DRV
    DRV[diff_drive_driver<br/>kinematics · odometry] -- wheel velocities --> GZ
    DRV -- "/odom" --> MC
```

| Layer | Language | Packages |
|---|---|---|
| Interfaces | ROS IDL | `physica_interfaces` (7 msgs, 3 srvs, 3 actions) |
| Control | C++17 | `physica_control` |
| Safety | C++17 | `physica_safety` |
| Networking | C++17 | `physica_network`, `sdk/python` |
| Perception / autonomy | Python 3.12 | `physica_perception`, `physica_autonomy` |
| Simulation | SDF / URDF | `physica_simulation`, `physica_description` |
| Monitoring | Python / TypeScript | `backend`, `dashboard` |
| Measurement | C++ / Python | `physica_benchmark`, `benchmarks` |

Details, timing model, QoS choices and design trade-offs: [`docs/ARCHITECTURE.md`](docs/ARCHITECTURE.md).

## Measured performance

Single host (AMD Ryzen 7 4800H), Linux (not a real-time OS); full report in
[`docs/BENCHMARKS.md`](docs/BENCHMARKS.md).

| Metric | Result |
|---|---|
| Python → C++ command latency (one-way, p50) | 0.12–0.45 ms, 0 % loss up to 1 kHz |
| Control loop (50 Hz) worst period error | 0.69 ms with all 16 threads loaded, 0 overruns |
| E-stop → wheel command zero (p50) | 1.5 ms (ROS service), 1.7 ms (network) |
| Network MOVE → wheel command (p50 / p99) | 9.4 / 21.4 ms |
| TCP round trip through the gateway (p50) | 0.083 ms |
| UDP telemetry loss (10 Hz, localhost) | 0 % |
| Odometry error after ~20 m (simulation) | 6–12 mm |
| Navigation goal error, ground truth (warehouse, ~20 m) | ≈ 0.20 m (tolerance 0.25 m) |
| A* plan on a 0.1 m grid | ~3 ms |

## Requirements

| | Minimum | Recommended |
|---|---|---|
| OS | Ubuntu 24.04 (native or WSL2), or any Linux with podman/docker | Ubuntu 24.04 |
| CPU / RAM | 4 cores / 8 GB | 8 cores / 16 GB |
| Disk | 6 GB (ROS 2 + Gazebo + project) | 10 GB |
| GPU | not required (headless software rendering works) | any, for the Gazebo GUI |
| Node.js | 20.19+ / 22 (dashboard build only) | 22 LTS |

## Installation

### Option A — Ubuntu 24.04 (native)

```bash
# ROS 2 Jazzy + Gazebo Harmonic + project dependencies: see docs/INSTALLATION.md, Parts B–C
sudo apt install ros-jazzy-desktop ros-dev-tools ros-jazzy-ros-gz ros-jazzy-gz-ros2-control \
  ros-jazzy-ros2-control ros-jazzy-ros2-controllers ros-jazzy-xacro ros-jazzy-rmw-cyclonedds-cpp \
  python3-opencv python3-numpy python3-psutil python3-matplotlib
python3 -m venv --system-site-packages ~/physica-venv && source ~/physica-venv/bin/activate
pip install fastapi "uvicorn[standard]" pydantic httpx onnxruntime

git clone https://github.com/ayuxsh009/physica.git && cd physica
source /opt/ros/jazzy/setup.bash
scripts/build.sh                      # colcon build + all tests
(cd dashboard && npm ci && npm run build)
```

### Option B — any Linux via container (Fedora, Arch, …)

```bash
git clone https://github.com/ayuxsh009/physica.git && cd physica
podman build -t localhost/physica-dev:jazzy -f docker/Containerfile docker/   # ~10 min, ~3.8 GB
scripts/dev_container.sh              # creates/starts the long-lived "physica-dev" container
scripts/ros_shell.sh scripts/build.sh # every ROS command goes through ros_shell.sh
(cd dashboard && npm ci && npm run build)   # on the host, Node 22
```

Low on disk? `docs/INSTALLATION.md` (Part F) shows how to keep the container on a separate data
partition. WSL2 instructions are in Part A.

> On Option B, prefix every command below with `scripts/ros_shell.sh` (e.g.
> `scripts/ros_shell.sh ros2 launch …`). On Option A, run them after
> `source ros2_ws/install/setup.bash`.

### Optional: YOLOX-Nano model

```bash
ros2_ws/src/physica_perception/scripts/download_yolox_nano.sh   # 3.5 MB, Apache-2.0
colcon build --packages-select physica_perception                 # installs the model
```

## Running

**Terminal 1 — simulation + full robot stack**

```bash
ros2 launch physica_bringup full.launch.py world:=arena headless:=true
```

| Argument | Values | Default |
|---|---|---|
| `world` | `arena`, `warehouse`, `obstacle_course`, `object_tracking` | `arena` |
| `headless` | `true` (no Gazebo window) / `false` | `false` |
| `camera` | enable the camera sensor | `true` |
| `perception` | start camera perception | `true` |
| `detector` | `classical`, `onnx`, `both` | `classical` |
| `gateway` | start the TCP/UDP gateway | `true` |
| `metrics` | per-process CPU/memory metrics | `true` |
| `initial_mode` | 0 IDLE, 1 MANUAL, 2 AUTONOMOUS, 3 EXTERNAL | `0` |

**Terminal 2 — Control Center**

```bash
cd backend && PHYSICA_BRIDGE=ros python3 -m uvicorn physica_backend.app:app --host 127.0.0.1 --port 8000
```

Open **http://localhost:8000** (Gazebo needs ~30 s to come up).
`PHYSICA_BRIDGE=fake` runs the dashboard without ROS (toy model, clearly labelled).

**Stop everything:** `Ctrl+C` in both terminals, then `scripts/stop_sim.sh`.

Other launch files: `sim_robot.launch.py` (simulation + control only), `robot.launch.py`
(control/safety pipeline without a simulator), `physica_simulation/sim.launch.py`
(Gazebo + robot model only).

## Using the Control Center

| Page | What you can do |
|---|---|
| **Overview** | mode, safety level and violations, autonomy state, pose (odometry vs ground truth), velocities, last navigation result, big E-STOP |
| **Robot Control** | choose the mode; drive with the on-screen pad or **W/A/S/D / arrows** (Space = stop); speed sliders; follow a **red/green/blue/yellow** target; live camera with detections |
| **Live Environment** | 2D map with LiDAR points, planned path, robot and ground-truth ghost; **click** = navigate there; **shift-click** = add mission waypoint → Run (optionally loop); drag to pan, wheel to zoom |
| **Performance** | control-loop frequency and jitter, command latency, CPU and memory per process |
| **Logs** | all ROS logs, filter by level and text |
| **Architecture** | pipeline diagram |

The **E-STOP** button is on every page. After an e-stop, type `RESET` to clear it, then select
a mode again; the robot stays in IDLE until you do.

API documentation (OpenAPI): **http://localhost:8000/docs**.

## Command-line usage

```bash
# Select a mode (0 IDLE, 1 MANUAL, 2 AUTONOMOUS, 3 EXTERNAL)
ros2 service call /physica/set_control_mode physica_interfaces/srv/SetControlMode "{mode: 1}"

# Navigate (switches to AUTONOMOUS automatically)
ros2 action send_goal --feedback /physica/navigate_to_goal physica_interfaces/action/NavigateToGoal \
  "{goal: {x: 8.5, y: 3.0}, tolerance: 0.25}"          # warehouse world

# Multi-waypoint mission
ros2 action send_goal /physica/execute_mission physica_interfaces/action/ExecuteMission \
  "{waypoints: [{x: 2.0, y: 2.0}, {x: -3.0, y: 3.0}, {x: 0.0, y: -3.5}], loop: false}"

# Follow a coloured target / stop following
ros2 topic pub --once /physica/autonomy/follow_target std_msgs/msg/String "{data: red}"
ros2 topic pub --once /physica/autonomy/follow_target std_msgs/msg/String "{data: stop}"

# Emergency stop and reset
ros2 service call /physica/emergency_stop physica_interfaces/srv/EmergencyStop "{reason: test}"
ros2 service call /physica/reset_robot physica_interfaces/srv/ResetRobot "{clear_estop: true, confirmation: RESET}"

# Watch state
ros2 topic echo /physica/safety/status
ros2 topic echo /physica/autonomy/state
```

More scenarios with expected results (including spawning an unmapped obstacle at runtime):
[`docs/DEMOS.md`](docs/DEMOS.md).

## Python SDK (no ROS needed)

Any machine with Python ≥ 3.8 can drive the robot through the gateway (`sdk/python`, no
third-party dependencies).

```python
import time
from physica_sdk import Mode, PhysicaClient

with PhysicaClient('127.0.0.1', 7400, name='my-app') as robot:
    print(f'round trip {robot.echo() * 1e3:.2f} ms')
    robot.set_mode(Mode.EXTERNAL)
    for _ in range(40):                  # 2 s forward; commands expire after ttl_s
        robot.move(0.2, 0.0, ttl_s=0.3)
        time.sleep(0.05)
    robot.stop()
    print(robot.latest_telemetry())      # pose, velocity, mode, safety (UDP, 10 Hz)
    print(robot.status())
```

Examples: `sdk/python/examples/drive_square.py`, `teleop_keyboard.py`.
Install as a package: `pip install -e sdk/python`.
Wire format: [`docs/COMMUNICATION_PROTOCOL.md`](docs/COMMUNICATION_PROTOCOL.md).

## Testing

```bash
scripts/ci_local.sh                              # everything, incl. headless Gazebo (~12 min)
PHYSICA_SKIP_SIM_TESTS=1 scripts/ci_local.sh     # without Gazebo (~2 min)
cd ros2_ws && launch_test src/physica_bringup/test/test_sim_navigation_launch.py   # one test
(cd sdk/python && python3 -m pytest -q tests)
(cd backend && python3 -m pytest -q tests)
```

| Test | Proves |
|---|---|
| unit tests (C++ / Python) | kinematics, odometry, PID, arbiter, safety gate, codec + fuzzing, A*, FSM, map generation, detectors |
| `test_pipeline_launch` | mode arbitration, e-stop latch and `RESET`, command watchdog |
| `test_failure_modes_launch` | LiDAR loss, obstacle block, safety-node crash |
| `test_gateway_launch` | SDK → gateway → robot, telemetry, frozen client, network e-stop |
| `test_sim_drive_launch` | Gazebo: odometry vs ground truth, obstacle stop, e-stop |
| `test_sim_navigation_launch` | A* navigation across the warehouse |
| `test_sim_avoidance_launch` | re-planning around an obstacle spawned at runtime |
| `test_sim_follow_launch` | colour detection + LiDAR fusion + following |

Simulation tests are judged on Gazebo ground truth, not on the robot's own estimate.
Run concurrent experiments on different `ROS_DOMAIN_ID`s. More: [`docs/TESTING.md`](docs/TESTING.md).

## Benchmarks

```bash
python3 benchmarks/run_benchmarks.py            # ~8 min; --quick ~2 min; --only s1,s6
```

Eight scenarios: command latency vs rate, throughput, control-loop jitter (idle and loaded),
TCP round trip, UDP telemetry loss, e-stop response, end-to-end command latency, DDS vendor ×
reliability. Output: `benchmarks/results/<timestamp>/` (`report.md`, `results.json`, CSV,
PNG). Reference results: `benchmarks/official/`, explained in
[`docs/BENCHMARKS.md`](docs/BENCHMARKS.md).

## Configuration

All runtime parameters live in
[`ros2_ws/src/physica_bringup/config/physica.yaml`](ros2_ws/src/physica_bringup/config/physica.yaml).

| Node | Key parameters (defaults) |
|---|---|
| `motion_controller` | `rate_hz` 50, `max_linear` 0.5 m/s, `max_angular` 1.5 rad/s, `max_linear_accel` 0.8, `lookahead` 0.45 m, `path_max_speed` 0.35 m/s, `goal_tolerance` 0.2 m, `default_command_ttl_s` 0.5 |
| `safety_controller` | `stop_distance` 0.35 m, `slow_distance` 0.9 m, `corridor_half_width` 0.22 m, `command_timeout_s` 0.5, `scan_timeout_s` 1.0 |
| `diff_drive_driver` | `wheel_separation` 0.34 m, `wheel_radius` 0.06 m, `command_timeout_s` 0.3, `gyro_weight` 0.98 |
| `network_gateway` | `bind_address` 127.0.0.1, `tcp_port` 7400, `session_timeout_ms` 2000, `max_move_rate_hz` 100, `allow_remote` false |

Backend environment variables: `PHYSICA_BRIDGE` (`ros`/`fake`), `PHYSICA_PUSH_HZ` (10),
`PHYSICA_USE_SIM_TIME` (false), `PHYSICA_DASHBOARD_DIST`.

## Project structure

```
ros2_ws/src/
  physica_interfaces/   messages, services, actions
  physica_description/  robot URDF/xacro, ros2_control config
  physica_simulation/   worlds, map generator, maps, bridge config, sim launch
  physica_control/      arbitration, path follower, PID, limiter, kinematics, odometry, loop
  physica_safety/       safety gate, e-stop latch, watchdogs
  physica_perception/   colour detector, tracker, geometry, ONNX detector
  physica_autonomy/     occupancy grid, A*, FSM, autonomy node
  physica_network/      protocol, CRC32, codec, TCP server, gateway
  physica_benchmark/    latency probe, metrics collector
  physica_bringup/      launch files, parameters, integration tests
sdk/python/             physica_sdk client + examples + tests
backend/                FastAPI app, ROS bridge, fake bridge, tests
dashboard/              React/TypeScript/Vite/Tailwind control center
benchmarks/             benchmark runner + reference results
scripts/                build, container, CI and helper scripts
docker/                 Containerfile (ROS 2 Jazzy + Gazebo + deps)
docs/                   architecture, protocol, installation, testing, demos, benchmarks, guide
```

## ROS interfaces

| Kind | Name | Type |
|---|---|---|
| topic | `/physica/cmd/{manual,autonomy,external}` | `RobotCommand` (reliable, 200 ms deadline) |
| topic | `/physica/cmd_vel/request` → `/physica/cmd_vel/safe` | `TwistStamped` |
| topic | `/physica/safety/status` | `SafetyStatus` (latched) |
| topic | `/physica/telemetry` | `RobotTelemetry` (10 Hz) |
| topic | `/physica/perception/objects`, `/physica/perception/obstacles` | `DetectedObjectArray`, `ObstacleSummary` |
| topic | `/physica/map`, `/physica/autonomy/path`, `/physica/autonomy/state` | `OccupancyGrid`, `Path`, `String` |
| topic | `/physica/metrics` | `PerformanceMetrics` |
| service | `/physica/set_control_mode`, `/physica/emergency_stop`, `/physica/reset_robot` | `SetControlMode`, `EmergencyStop`, `ResetRobot` |
| action | `/physica/navigate_to_goal`, `/physica/execute_mission` | `NavigateToGoal`, `ExecuteMission` |
| action | `/physica/follow_path` (internal) | `FollowPath` |

## Troubleshooting

| Symptom | Fix |
|---|---|
| `ros2: command not found` | `source /opt/ros/jazzy/setup.bash` (or use `scripts/ros_shell.sh`) |
| Dashboard shows "No telemetry" | the launch in terminal 1 is not running yet / still starting (~30 s) |
| Robot does not move when driving | select **MANUAL** mode; check that E-STOP is not latched |
| Robot does not move after RESET | the mode returns to IDLE after a reset — select a mode again |
| Odd latencies, duplicate nodes | leftovers from a previous run: `scripts/stop_sim.sh`; use separate `ROS_DOMAIN_ID`s |
| Two simulations at once | give each its own `ROS_DOMAIN_ID`; the launch file then also gives Gazebo its own partition (`physica_d<id>`) — Gazebo's transport ignores ROS domains |
| Gazebo GUI black / crashes | run with `headless:=true` and use the dashboard |
| `podman build` fails with "no space left" | free ~10 GB or use a data partition (INSTALLATION.md Part F) |
| Container commands fail after reboot | `scripts/dev_container.sh` (and mount the data partition if used) |

## Limitations and roadmap

Current limitations:
* Simulation only; no hardware driver yet.
* Maps come from the world files (no SLAM); no frontier exploration.
* The gateway and web API have **no authentication or encryption** — they bind to localhost.
* YOLOX-Nano runs (≈ 17 ms/frame) but its accuracy on the simulated scenes is not evaluated;
  colour detection is used for the demos.
* No network impairment (delay/loss) tests; no real-time kernel.

Roadmap ideas: hardware driver for a real differential-drive base, SLAM (slam_toolbox),
COCO-class objects in the worlds to evaluate the learned detector, authentication + TLS for
remote access, `tc netem` network tests, Gazebo GUI in the container.

## Documentation

| Document | Content |
|---|---|
| [`docs/ARCHITECTURE.md`](docs/ARCHITECTURE.md) | data flow, safety chain, timing and threading, frames, QoS, design trade-offs |
| [`docs/COMMUNICATION_PROTOCOL.md`](docs/COMMUNICATION_PROTOCOL.md) | wire protocol v1 |
| [`docs/INSTALLATION.md`](docs/INSTALLATION.md) | Ubuntu, WSL2 and container setup |
| [`docs/TESTING.md`](docs/TESTING.md) | test strategy and what each test proves |
| [`docs/DEMOS.md`](docs/DEMOS.md) | reproducible demos with expected results |
| [`docs/BENCHMARKS.md`](docs/BENCHMARKS.md) | benchmark method and results |
| [`docs/LEARNING_GUIDE.md`](docs/LEARNING_GUIDE.md) | concepts in code order, with exercises |
| [`PLAN.md`](PLAN.md) | original design, roadmap and risk register |
| [`CHANGELOG.md`](CHANGELOG.md) | release notes |

## License

Apache License 2.0 — see [`LICENSE`](LICENSE).
