# Physica — Project Plan

> Bridging Artificial Intelligence and Physical Robotics through Low-Latency Communication and Autonomous Control.

Repository: `physica-robotics` · License: Apache-2.0 (proposed) · Status: **Phases 0–8 implemented** — see §7

This document is the single source of truth for scope, architecture, interfaces and progress.
Every status marker below reflects what has actually been built and verified — nothing more.

Status legend: ✅ verified · 🟡 implemented, not yet verified · 🔨 in progress · ⬜ planned · ❌ blocked

---

## 1. Environment Inspection (2026-11-01)

Host: Windows 11 Home (build 26300), AMD Ryzen 7 4800H (8C/16T), 16 GB RAM, AMD Radeon iGPU + NVIDIA RTX 3050 Laptop GPU.

| Tool | Found | Notes |
|---|---|---|
| WSL | ✅ 2.6.1, kernel 6.6.87, WSLg 1.0.66 | Supports `wsl --install --location` and `wsl --manage --move` |
| Ubuntu 24.04 distro | ❌ **missing** | Only `docker-desktop` distro present (stopped) |
| ROS 2 Jazzy | ❌ missing | Installed inside Ubuntu 24.04 (Phase 0 instructions) |
| Gazebo Harmonic | ❌ missing | Installed via `ros-jazzy-ros-gz` |
| Git | ✅ 2.47.1 (Windows) | Will also be installed inside Ubuntu |
| GitHub CLI | ✅ 2.104.0 | Not used for pushing without approval |
| Python (Windows) | ⚠️ 3.8.3 | **Not used.** ROS 2 Jazzy needs Ubuntu's system Python 3.12 |
| Node.js (Windows) | ⚠️ 20.18.0 / npm 11.4.1 | Too old for Vite 7 (needs ≥20.19 or ≥22.12). Use Node 22 LTS inside WSL |
| g++ (MSYS2) | ⚠️ 14.2.0 | **Not used.** All C++ builds happen in Ubuntu with GCC 13 |
| CMake, clang-format | ❌ missing on Windows | Installed inside Ubuntu |
| Docker Desktop | ✅ 28.5.1 | Used for CI-parity images later (optional) |

Disk: **C: has only 12.4 GB free** — too little for an Ubuntu + ROS 2 + Gazebo install (~15–20 GB).
H: has 140 GB free. **The WSL distro must be installed on H:** (see `docs/INSTALLATION.md`).

**Update:** the owner has a **native Ubuntu dual-boot** on this machine. That is now the **primary development
environment** (best performance, no WSLg graphics issues, real NVIDIA driver). WSL2 instructions remain as an
alternative. Ubuntu version still to be confirmed. It must be 24.04 for ROS 2 Jazzy.

**Update 2026-11-04 (Phase 1):** the Linux dev host is actually **Fedora 44** (kernel 7.1, GCC 16, Python 3.14,
CMake 4.3, Node 22.22, podman 5.8), not Ubuntu 24.04. ROS 2 Jazzy has no supported Fedora packages, so all ROS work
runs in the official **`ros:jazzy-ros-base` (Ubuntu 24.04) container via rootless podman**, with the repo
bind-mounted (`scripts/ros_shell.sh`). Root filesystem has **only 7.5 GB free** (see R14). An unmounted 50 GB ext4
partition labelled `root` exists (`nvme1n1p8`) — possibly the planned Ubuntu install; unverified.
The repo currently lives at `~/Desktop/Physica` (ext4), not `~/physica-robotics`.

### Consequences

1. **Nothing in this project can be built or tested on the current Windows host as-is.** Phase 0 is documentation-only.
   Development moves to the native Ubuntu boot from Phase 1.
2. The repository should live **inside the WSL ext4 filesystem** (e.g. `~/physica-robotics`), not on `/mnt/h`.
   Building ROS 2 across the Windows 9P mount is 5–20× slower and breaks file watchers (Vite, colcon).
3. Recommended workflow from Phase 1 onward: develop **inside WSL** (or VS Code Remote-WSL) so that
   every build and test is actually executed on Linux. Code edited on the Windows side cannot be
   built or verified there.

---

## 2. Final System Architecture

```mermaid
flowchart TB
    subgraph SIM["Gazebo Harmonic (physica_simulation)"]
        BOT["Physica Bot<br/>diff-drive · camera · LiDAR · IMU"]
    end

    subgraph BRIDGE["ros_gz_bridge"]
    end

    BOT -- "/camera/image_raw, /scan, /imu, /joint_states" --> BRIDGE

    subgraph PY["Python — AI & Decision"]
        PER["perception_node<br/>(classical CV | ONNX detector)<br/>LiDAR obstacle analysis"]
        AUT["autonomy_node<br/>FSM · A* planner · missions"]
    end

    subgraph CPP["C++ — Control, Safety, Networking"]
        MC["motion_controller<br/>arbitration · PID heading ·<br/>waypoint following · accel limits"]
        SAF["safety_controller<br/>e-stop latch · collision gate ·<br/>watchdogs · limit enforcement"]
        DRV["diff_drive_driver<br/>kinematics · wheel odometry ·<br/>output watchdog"]
        NET["network_gateway<br/>TCP commands · UDP telemetry"]
        BEN["metrics_collector<br/>latency · jitter · CPU/mem"]
    end

    BRIDGE --> PER
    PER -- "DetectedObjectArray, ObstacleSummary" --> AUT
    AUT -- "FollowPath action / RobotCommand (autonomy)" --> MC
    NET -- "RobotCommand (external)" --> MC
    API -- "RobotCommand (manual)" --> MC
    MC -- "/physica/cmd_vel/request" --> SAF
    SAF -- "/physica/cmd_vel/safe" --> DRV
    DRV -- "wheel velocity commands" --> BRIDGE
    BRIDGE -- "ros2_control (gz_ros2_control)" --> BOT
    DRV -- "/odom, TF" --> MC
    DRV -- "/odom" --> AUT
    SAF -- "SafetyStatus" --> MC
    MC -- "RobotTelemetry" --> NET
    MC -- "RobotTelemetry" --> API
    BEN -- "PerformanceMetrics" --> API

    subgraph WEB["Monitoring"]
        API["FastAPI gateway<br/>(rclpy in background thread)"]
        UI["Physica Control Center<br/>React · TS · Vite · Tailwind"]
    end
    API <-- "REST + WebSocket" --> UI
    EXT["External Python SDK client"] <-- "TCP :7400 / UDP :7401 (localhost)" --> NET
```

### Key architectural decisions

| # | Decision | Reason |
|---|---|---|
| A1 | **Safety controller is the only path to the actuators.** `diff_drive_driver` subscribes *only* to `/physica/cmd_vel/safe`. | Manual, autonomous and external commands all pass the same gate; none can bypass it in the designed graph. |
| A2 | Our C++ code owns differential-drive kinematics and wheel odometry. Gazebo is driven through `gz_ros2_control` with a `JointGroupVelocityController` on the two wheel joints. | Puts real robotics math (kinematics, odometry integration) in our C++ instead of hiding it in a stock plugin. Fallback: Gazebo `DiffDrive` system plugin if `gz_ros2_control` proves unstable (risk R4). |
| A3 | The control loop runs in a **dedicated `std::thread`** using `steady_clock::sleep_until`, not an executor timer. ROS callbacks write into mutex/atomic-protected shared state. | Lets us measure execution time and jitter precisely and keeps control timing independent of executor load. |
| A4 | **Arbitration by control mode**: `MANUAL`, `AUTONOMOUS`, `EXTERNAL`, `IDLE`. Only commands whose source matches the active mode are accepted; mode changes go through the `SetControlMode` service. E-stop is outside arbitration and wins always. | Simple, deterministic, explainable; sources cannot conflict. |
| A5 | **A\* runs in Python (autonomy); path following runs in C++** via a custom `FollowPath` action served by `motion_controller`. | Satisfies "planner output actually drives the robot through the C++ controller". |
| A6 | Map source: occupancy grids **generated offline from each world's SDF** by a script, plus live LiDAR obstacle overlay. No SLAM. | Keeps scope realistic; SLAM is a stretch goal. |
| A7 | Localization: **wheel odometry** (default). Gazebo ground-truth pose is published separately and used **only to measure navigation error**, clearly labeled. | Honest separation of what the robot knows from what the simulator knows. |
| A8 | Network protocol: **binary, length-prefixed frames with CRC32**, no JSON library in C++. Same frame format on TCP and UDP. | Makes framing/parsing a real, testable piece of C++; trivial to implement in Python with `struct`. |
| A9 | FastAPI runs `rclpy` in a background thread with a `MultiThreadedExecutor`; data crosses into asyncio via `loop.call_soon_threadsafe`. | The web server can never block a ROS callback, and ROS can never block the event loop. |
| A10 | One-way latency within one host uses `CLOCK_MONOTONIC` stamps carried in messages (monotonic is system-wide on Linux). Cross-machine latency uses round-trip echo only. All benchmark timing uses wall/monotonic time, never `use_sim_time`. | Correct and clearly documented measurement methodology. |
| A11 | Learned model: **YOLOX-Nano (Apache-2.0) via ONNX Runtime CPU.** Not YOLOv8 (AGPL-3.0 would conflict with an Apache-2.0 repo). | License compatibility; ~4 MB model, runs on CPU. |

---

## 3. Technology Choices

| Area | Choice | Why |
|---|---|---|
| OS | Ubuntu 24.04 LTS (WSL2 or native) | Tier-1 platform for ROS 2 Jazzy |
| Middleware | ROS 2 Jazzy Jalisco (LTS to May 2029) | Current LTS; officially paired with Gazebo Harmonic |
| Simulator | Gazebo Harmonic (gz-sim 8) via `ros-jazzy-ros-gz` | The officially supported Gazebo for Jazzy |
| Actuation | `gz_ros2_control` + `ros2_controllers` | Standard ROS 2 hardware abstraction |
| DDS | Default `rmw_fastrtps_cpp`; CycloneDDS compared in QoS benchmarks | Benchmark scenario 8 |
| C++ | C++17, GCC 13, CMake ≥ 3.22, ament_cmake | Jazzy default; C++17 is fully supported by all ROS 2 headers |
| C++ tests | GoogleTest via `ament_cmake_gtest`, `launch_testing` | Standard ROS 2 tooling |
| Python | 3.12 (system), rclpy, OpenCV 4.6 (apt `python3-opencv`), NumPy | Must match the Python that ROS 2 is built against |
| Inference | `onnxruntime` (CPU) installed in a venv with `--system-site-packages` | Ubuntu 24.04 blocks system `pip install` (PEP 668) |
| Web backend | FastAPI + Uvicorn + Pydantic v2 | Async, typed, WebSocket support |
| Frontend | React 18, TypeScript, Vite, Tailwind CSS, Recharts, lucide-react | As specified; Node 22 LTS in WSL |
| Lint/format | clang-format (Google-based style), ament_lint, Ruff, ESLint | |
| CI | GitHub Actions on `ubuntu-24.04` with `ros-tooling/setup-ros` (Jazzy) | Reproducible, official ROS tooling |
| Containers | Docker image based on `ros:jazzy-ros-base` (optional local + CI parity) | |

---

## 4. ROS 2 Packages and Responsibilities

| Package | Lang | Responsibility | Nodes / artefacts |
|---|---|---|---|
| `physica_interfaces` | IDL | All custom msgs, srvs, actions | — |
| `physica_description` | URDF/Xacro | Physica Bot model, sensors, `ros2_control` tags, RViz config | `robot_state_publisher` launch |
| `physica_simulation` | SDF/Python launch | 4 worlds, bridge config, headless mode, pre-generated maps | `gz sim`, `ros_gz_bridge`, spawn |
| `physica_control` | C++ | Arbitration, motion control, PID, waypoint following, accel limiting, kinematics, odometry | `motion_controller`, `diff_drive_driver` |
| `physica_safety` | C++ | E-stop latch, collision gate, limit enforcement, stale/invalid command rejection, sensor & comm watchdogs | `safety_controller` |
| `physica_perception` | Python | Camera + LiDAR processing; classical CV and ONNX detector; tracking; visualization | `perception_node`, `lidar_node` |
| `physica_autonomy` | Python | FSM, A*, occupancy grid, exploration, target following, missions, recovery | `autonomy_node` |
| `physica_network` | C++ | TCP/UDP gateway, framing, client sessions, heartbeat, command queue | `network_gateway` |
| `physica_benchmark` | C++ + Python | Timing probes, load generators, metrics collector, stats, report export | `metrics_collector`, `latency_probe`, scripts |
| `physica_bringup` | Python launch | Full-system and per-demo launch files, parameter YAMLs | launch files |

Outside `ros2_ws`: `backend/` (FastAPI), `dashboard/` (React), `sdk/python/` (`physica_sdk` client), `benchmarks/`, `scripts/`, `docker/`, `docs/`.

### Core C++ libraries (ROS-independent, unit-testable)

Each C++ package splits a pure library (no `rclcpp`) from a thin ROS node wrapper:

- `physica_control`: `PidController`, `VelocityLimiter` (accel/decel ramp), `DiffDriveKinematics`, `OdometryIntegrator`, `WaypointFollower`, `CommandArbiter`, `PeriodicLoop` (timing + jitter stats)
- `physica_safety`: `SafetyGate`, `EmergencyStopLatch`, `Watchdog`, `CommandValidator`
- `physica_network`: `FrameCodec`, `Crc32`, `ThreadSafeQueue<T>`, `TcpServer`, `UdpPublisher`, `ClientSession`
- shared header-only utils where duplication would otherwise occur

---

## 5. Communication Interfaces (`physica_interfaces`)

### Messages

```text
# RobotCommand.msg
uint8 SOURCE_MANUAL=0
uint8 SOURCE_AUTONOMY=1
uint8 SOURCE_EXTERNAL=2
std_msgs/Header header          # frame + ROS time
uint64 command_id               # monotonically increasing per source
uint64 sent_monotonic_ns        # CLOCK_MONOTONIC at publish (latency benchmarking)
uint8 source
float64 linear_x                # m/s
float64 angular_z               # rad/s
uint8 priority                  # 0..255, used for tie-breaking within a source
float32 ttl_s                   # command validity; stale after header.stamp + ttl
```

```text
# RobotTelemetry.msg
std_msgs/Header header
string robot_id
uint64 sequence
geometry_msgs/Pose2D pose            # from wheel odometry
float64 linear_velocity
float64 angular_velocity
uint8 control_mode                   # IDLE/MANUAL/AUTONOMOUS/EXTERNAL
string autonomy_state                # FSM state name
SafetyStatus safety
```

```text
# SafetyStatus.msg
uint8 OK=0
uint8 LIMITED=1          # speed reduced (obstacle proximity)
uint8 BLOCKED=2          # forward motion blocked
uint8 ESTOP=3            # latched emergency stop
uint8 FAULT=4            # sensor/comm timeout
std_msgs/Header header
uint8 level
string[] active_violations
float32 min_obstacle_distance
bool estop_latched
```

```text
# DetectedObject.msg
string class_name
float32 confidence             # 1.0 for classical CV (rule-based, not a probability)
int32 track_id
sensor_msgs/RegionOfInterest bbox
geometry_msgs/Point centroid_px
float32 bearing_rad            # from camera intrinsics
float32 distance_m             # NaN if unknown; fused from LiDAR at matching bearing
string detector                # "classical" | "onnx:yolox_nano"

# DetectedObjectArray.msg
std_msgs/Header header
DetectedObject[] objects
float32 processing_time_ms

# ObstacleSummary.msg   (LiDAR-derived)
std_msgs/Header header
float32 min_distance_front
float32 min_distance_left
float32 min_distance_right
float32 min_distance_rear
float32 closest_bearing_rad
bool valid
```

```text
# PerformanceMetrics.msg
std_msgs/Header header
string node_name
float64 command_latency_ms_mean
float64 command_latency_ms_p99
float64 message_throughput_hz
float64 control_loop_frequency_hz
float64 control_loop_jitter_ms
float64 control_loop_exec_time_ms
uint64 dropped_messages
float32 cpu_percent
float32 memory_mb
uint32 window_samples
```

### Services

| Service | Request | Response | Server |
|---|---|---|---|
| `EmergencyStop` | `string reason` | `bool success, string message` | `safety_controller` |
| `ResetRobot` | `bool clear_estop, string confirmation` (must equal `"RESET"`) | `bool success, string message` | `safety_controller` (+ `motion_controller` resets state) |
| `SetControlMode` | `uint8 mode` | `bool success, uint8 previous_mode, string message` | `motion_controller` |

### Actions

| Action | Goal | Feedback | Result | Server |
|---|---|---|---|---|
| `NavigateToGoal` | `geometry_msgs/Pose2D goal, float32 tolerance` | `distance_remaining, state, path_length` | `bool success, string reason, duration` | `autonomy_node` |
| `ExecuteMission` | `Pose2D[] waypoints, bool loop` | `current_index, state` | `bool success, uint32 completed, string reason` | `autonomy_node` |
| `FollowPath` (internal) | `nav_msgs/Path path, float32 max_speed` | `current_index, cross_track_error` | `bool success, string reason` | `motion_controller` |

### Topics and QoS

| Topic | Type | QoS | Rationale |
|---|---|---|---|
| `/camera/image_raw`, `/scan`, `/imu` | sensor_msgs | **Best effort**, volatile, depth 5 | Fresh data beats complete data; retransmits would add latency |
| `/physica/cmd/{manual,autonomy,external}` | RobotCommand | **Reliable**, volatile, depth 10, deadline 200 ms | Commands must not be silently lost; deadline makes missing commands observable |
| `/physica/cmd_vel/request`, `/physica/cmd_vel/safe` | TwistStamped | Reliable, volatile, depth 1 | Only the newest command matters; never act on a queued old one |
| `/physica/safety/status` | SafetyStatus | Reliable, **transient local**, depth 1 | Late joiners (dashboard) immediately learn if e-stop is latched |
| `/physica/telemetry` | RobotTelemetry | Best effort, volatile, depth 10 | High-rate state; occasional loss is harmless |
| `/physica/map` | OccupancyGrid | Reliable, transient local, depth 1 | Static data for late joiners |
| `/physica/perception/objects`, `/obstacles` | custom | Best effort, depth 5 | Sensor-derived stream |
| `/physica/metrics` | PerformanceMetrics | Reliable, depth 10 | Low rate; we want every sample |

---

## 6. Network Gateway Protocol (summary — full spec in `docs/COMMUNICATION_PROTOCOL.md`, Phase 4)

- TCP `127.0.0.1:7400` (commands, status, heartbeats); UDP `127.0.0.1:7401` (telemetry stream to registered clients).
- Frame: `magic "PHY1" (4) | version (1) | type (1) | flags (2) | seq (4) | timestamp_ns (8) | payload_len (4) | payload | crc32 (4)`, little-endian. Max payload 4 KiB.
- Message types: `HELLO`, `HELLO_ACK`, `HEARTBEAT`, `MOVE`, `STATUS_REQ`, `STATUS`, `ESTOP`, `ACK`, `NACK`, `TELEMETRY`, `ECHO` (latency probe), `BYE`.
- Heartbeat every 500 ms; session timeout 2 s → gateway publishes zero command and drops the session.
- No authentication or encryption: **localhost only by default**; binding elsewhere requires an explicit flag and prints a warning.

---

## 7. Implementation Roadmap

| Phase | Scope | Exit criteria (summary) | Status |
|---|---|---|---|
| 0 | Planning, environment, setup docs | `PLAN.md`, `docs/INSTALLATION.md`, approved by owner | ✅ |
| 1 | Repo init, workspace, `physica_interfaces`, C++ ↔ Python pub/sub | `colcon build` clean; Python publishes `RobotCommand`, C++ receives it; tests pass | ✅ |
| 2 | URDF, 4 worlds, `physica_control`, `physica_safety`, odometry | Robot moves in Gazebo from C++ commands; e-stop + watchdog tested; loop jitter measured | ✅ |
| 3 | Perception (CV + ONNX), LiDAR, FSM, A*, autonomy integration | Robot navigates to a goal in the warehouse via A* + FollowPath; follows a colored target | ✅ (ONNX quality 🟡) |
| 4 | TCP/UDP gateway, Python SDK, arbitration | External client drives robot; telemetry received; disconnect stops robot | ✅ |
| 5 | Benchmarks (8 scenarios), reports | CSV/JSON/MD/PNG produced from real runs | ✅ `docs/BENCHMARKS.md` |
| 6 | FastAPI + React dashboard | Dashboard shows live telemetry and drives the robot | ✅ (browser interaction 🟡) |
| 7 | Integration tests, failure tests, CI | CI green on real runs; failing tests not masked | ✅ local CI passes; GitHub workflow added |
| 8 | Docs, learning guide, demos, release | All docs complete; claims match verified features | ✅ |

**Interface changes made during implementation** (all backward-compatible additions):
`PerformanceMetrics` + `control_loop_jitter_p99_ms`, `control_loop_jitter_max_ms`,
`control_loop_overruns`; protocol message `SET_MODE` (13); MOVE flag bit 0 = ACK requested.
Design changes are listed in `docs/ARCHITECTURE.md` → "Deviations from PLAN.md".

Each phase ends with: file list, explanation, build/run commands, real test results, known issues, updated
`PLAN.md` and `CHANGELOG.md`, and a stop for approval.

---

## 8. Minimum Viable Product vs Stretch Goals

### MVP (must ship)

- Physica Bot in Gazebo (arena + warehouse worlds) driven by our C++ control + safety pipeline
- Wheel odometry, configurable limits, PID heading control, waypoint following, watchdogs, latched e-stop
- Classical CV color-target detection + tracking; LiDAR obstacle summary
- FSM with all 9 states; A* on occupancy grid driving `FollowPath`
- TCP/UDP gateway + Python SDK; external control demo; disconnect watchdog demo
- Benchmarks: command latency, loop timing/jitter, TCP RTT, UDP loss, e-stop response — exported to CSV/JSON/MD/PNG
- FastAPI + dashboard pages: Overview, Robot Control, Live Environment (2D), Performance, Logs
- GoogleTest + Pytest unit tests; launch tests for the core pipeline; CI build + unit tests

### Stretch

- YOLOX-Nano ONNX detection producing useful detections on simulated objects (risk R6)
- Obstacle course + object-tracking worlds polished; IMU fusion into odometry (complementary filter)
- Mission Planner + Architecture pages with interactive diagram; live camera feed with overlays in dashboard
- QoS / DDS vendor comparison benchmark; simulated delay/loss via `tc netem`
- Headless integration tests in CI with Gazebo running
- Docker Compose full-stack bring-up
- SLAM (slam_toolbox) instead of pre-generated maps

---

## 9. Risks and Compatibility Issues

| ID | Risk | Impact | Mitigation |
|---|---|---|---|
| R1 | Only 12.4 GB free on C: | WSL install fails or fills system drive | Install distro on H: (`wsl --install --location`), see install guide |
| R2 | Building on `/mnt/h` (Windows FS) is very slow, breaks inotify | Slow builds, Vite HMR broken | Keep repo in WSL ext4 home dir |
| R3 | Gazebo GUI (Ogre2) on WSLg with hybrid AMD+NVIDIA GPU can crash or render black | No GUI | Headless mode (`gz sim -s --headless-rendering`); fallbacks `LIBGL_ALWAYS_SOFTWARE=1`, `--render-engine ogre`; RViz/dashboard for visualization |
| R4 | `gz_ros2_control` timing / controller spawn races under WSL | Robot doesn't move | Launch ordering with event handlers; fallback to Gazebo `DiffDrive` plugin (documented trade-off) |
| R5 | PEP 668 blocks `pip install` into system Python 3.12 | onnxruntime/FastAPI install fails | venv with `--system-site-packages`; ROS Python entry points use `/usr/bin/env python3` shebang |
| R6 | COCO-trained detector may not recognize low-poly Gazebo meshes | Weak AI detections | **Materialised**: worlds contain no COCO objects; ONNX pipeline verified for loading/speed only; classical CV used for demos |
| R7 | Camera sensors need rendering even headless; EGL may be unavailable in WSL | No camera data headless | Test early in Phase 2; fallback: Mesa software EGL; LiDAR-only autonomy still works |
| R8 | WSL2 is not a real-time OS; scheduler jitter from Windows host | Larger loop jitter | Measure and report honestly; no real-time claims |
| R9 | Sim slower than real-time on a laptop (real-time factor < 1) | Timeouts misfire | Watchdog timeouts in wall time but configurable; report RTF in benchmarks |
| R10 | Windows Node 20.18 too old for Vite 7 | Frontend build fails on Windows | Node 22 LTS via nvm inside WSL |
| R11 | ROS topics have no access control (without SROS2) | A rogue node could publish to `/physica/cmd_vel/safe` | Documented limitation; driver checks publisher count and warns if >1 |
| R12 | WSL2 NAT networking: Windows browser → WSL services | Dashboard unreachable | WSL forwards `localhost` by default; optionally `networkingMode=mirrored` |
| R13 | YOLOv8 is AGPL-3.0 | License conflict | Use YOLOX-Nano (Apache-2.0) ✅ |
| R16 | `use_sim_time` makes every rclpy node process Gazebo's 250 Hz `/clock` | ~1 CPU core per Python node (measured) | Python nodes on wall time; C++ nodes keep sim time ✅ |
| R17 | Concurrent experiments on one `ROS_DOMAIN_ID` cross-talk | Corrupted measurements (happened once) | Separate domains per run; `ci_local.sh` uses 77 ✅ |
| R14 | Fedora root FS has 7.5 GB free; Gazebo + `ros-jazzy-ros-gz` image adds ~3–5 GB | Phase 2 image build/pull may fill the disk | **Materialised**: `podman build` ran out of space while committing; deps installed into a long-lived container instead (`scripts/dev_container.sh`); ~3.5 GB left. Mounting `nvme1n1p8` needs root (owner action) |
| R15 | Host is Fedora 44, ROS 2 Jazzy runs in a container | Gazebo GUI needs X11/Wayland + GPU passthrough into the container | Phase 2: headless Gazebo first; GUI via `--device /dev/dri` + Wayland/X11 socket mount; NVIDIA via CDI if needed |

---

## 10. Open Questions for the Owner

1. **License**: Apache-2.0 proposed (ROS ecosystem norm, patent grant). MIT acceptable alternative.
2. **Repository root**: Phase 0 files are in `H:\Physica`. Plan is to create the git repo at `~/physica-robotics` on the native Ubuntu install (ext4, not the NTFS partition) and copy these files there in Phase 1.
3. **Where development runs**: from Phase 1, on the native Linux boot so builds and tests are executed for real.
4. **Git identity / remote**: no GitHub remote will be created or pushed without explicit approval.
