# Physica Learning Guide

A path through the codebase for someone who wants to understand how an AI-driven robot is put
together. Each step names the concept, the file that implements it, the test that pins it
down, and an exercise. Read them in order; later steps build on earlier ones.

## 0. Run it first

```bash
scripts/dev_container.sh                       # once (non-Ubuntu host), or follow INSTALLATION.md
scripts/ros_shell.sh scripts/build.sh          # build + all tests
scripts/ros_shell.sh ros2 launch physica_bringup full.launch.py world:=arena headless:=true
# second terminal:
scripts/ros_shell.sh bash -c 'cd backend && PHYSICA_BRIDGE=ros python3 -m uvicorn physica_backend.app:app'
# open http://localhost:8000
```

## 1. Messages are contracts — `physica_interfaces`

ROS 2 nodes only share typed messages. Look at `msg/RobotCommand.msg`: a command carries its
source, an id (to detect loss), a monotonic send time (to measure latency) and a TTL (so a
stale command can never move the robot). *Exercise:* find every publisher and subscriber of
`RobotCommand` (`grep -r RobotCommand ros2_ws/src --include=*.cpp --include=*.py`).

## 2. Quality of Service is part of the interface

`physica_control/include/physica_control/qos.hpp` and PLAN.md §5. Reliable vs best effort,
depth, durability, deadline. A real bug from this project: the autonomy node published
commands without the 200 ms deadline the subscriber requested; DDS considered them
incompatible and silently dropped every message (ROS only logged a warning). *Exercise:*
remove `deadline=` from `COMMAND_QOS` in `autonomy_node.py` and run `test_sim_follow_launch.py`.

## 3. Differential-drive kinematics — `diff_drive_kinematics.cpp`

`v_l = (v − ωL/2)/r`, `v_r = (v + ωL/2)/r`. Saturation scales both wheels by the same factor so
the *curvature* is preserved (the robot follows the same arc, just slower). Tests:
`test_kinematics_odometry.cpp`. *Exercise:* derive the forward kinematics and check `ToBodyTwist`.

## 4. Odometry and why it drifts — `odometry_integrator.cpp`

Integrates wheel angles with the exact arc solution. Test `FullCircleReturnsToStart` proves the
maths; simulation shows reality: wheel slip during turns corrupts the heading, and heading
error grows into position error. Measured: 0.415 m error after 20 m with wheels only, 0.012 m
with the IMU gyro providing heading (`UpdateWithGyro`, complementary weight 0.98).
*Exercise:* set `gyro_weight: 0.0` in `physica_bringup/config/physica.yaml`, run
`test_sim_navigation_launch.py`, compare `odom error` in the result.

Two simulation lessons found while testing: cylinder wheels touch the ground at their rims
(effective track 12 % narrower → robot turns 12 % faster than commanded); four contact points
at equal height let the casters carry the load so the drive wheels slip. Both are in the URDF
comments.

## 5. Control loops and timing — `periodic_loop.cpp`, `pid_controller.cpp`, `velocity_limiter.cpp`

A loop on a dedicated thread with `sleep_until(next)` (absolute deadlines do not accumulate
drift, unlike `sleep_for(period)`). Jitter = |actual period − nominal|, measured and published.
PID with integral clamping (anti-windup). Acceleration limiting with a separate (stronger)
deceleration limit. *Exercise:* run `benchmarks/run_benchmarks.py --only s3` and compare
idle vs loaded jitter.

## 6. Path following — `waypoint_follower.cpp`

Project the robot onto the path (only forward, so progress is monotonic), aim at a "carrot"
`lookahead` metres further, steer with a heading PID, rotate in place when the error is large,
slow down near the goal. *Exercise:* change `lookahead` and watch `ReachesGoalOnLShapedPath`'s
corner cutting (`max_cte`).

## 7. Arbitration — `command_arbiter.cpp`

Three command sources, one robot. The active *mode* decides which source is listened to;
everything else is ignored, not blended. Commands expire (TTL); a higher-priority command
within the same source wins until it expires. *Exercise:* read `test_follower_arbiter.cpp`.

## 8. Safety as a separate layer — `physica_safety`

`EvaluateGate` is a pure function: e-stop > invalid input > sensor fault > stale command >
limits > obstacle corridor. Pure functions are easy to test exhaustively
(`test_safety_core.cpp`). The node adds watchdogs and the latch. The driver adds a last-line
watchdog of its own: kill `safety_controller` and the wheels stop 0.3 s later
(`test_failure_modes_launch.py`). *Exercise:* why is rotation in place allowed when blocked?

## 9. Event-driven vs periodic

The first benchmark showed e-stop → wheel-zero ≈ 19 ms, always: each stage only published on its
own 50 Hz timer. Making safety and driver react to incoming messages (timers kept as
watchdogs) cut it to ≈ 1 ms. The fixed-rate motion_controller loop was kept on purpose: its
timing is what we measure and tune. *Exercise:* make `Tick(true)` in the request callback of
`safety_controller_node.cpp` a no-op, rebuild and rerun `benchmarks/run_benchmarks.py --only s6,s7`.

## 10. Perception — `physica_perception`

Classical: HSV thresholds → morphology → contours → bounding boxes (`color_detector.py`).
Geometry: pixel column → bearing using the focal length (`geometry.py`), bearing → LiDAR range
(sensor fusion in its simplest form). Tracking: greedy nearest-centroid association
(`tracker.py`). Learned: YOLOX-Nano via ONNX Runtime (`onnx_detector.py`) — the decode/NMS
maths is unit-tested without the model. *Exercise:* why does red need two HSV ranges?

## 11. Maps and planning — `physica_simulation/generate_map.py`, `physica_autonomy/astar.py`

The map is rasterised from the world file (no SLAM). Inflation by the robot radius turns "robot
of size r" into "point robot"; a soft cost band keeps paths away from walls. A* with an
octile heuristic, no corner cutting, then line-of-sight simplification. *Exercise:* plan in
the warehouse map with `soft_cost=0` and compare paths.

Performance lesson: a numpy-based dilation made ~100 small numpy calls. In a multi-threaded
rclpy process each call can wait for the GIL; one plan took 9 s in the node vs 4 ms in a
script. One `cv2.dilate` call fixed it (3 ms). Second lesson: `use_sim_time` makes rclpy
process every `/clock` message (250 Hz) in Python — about one CPU core per node.

## 12. Decision making — `physica_autonomy/fsm.py`, `autonomy_node.py`

An explicit transition table (`TRANSITIONS`) is easier to test and reason about than nested
ifs: every state is reachable and leavable (`test_every_state_reachable_and_leavable`), e-stop
is reachable from every state. A real bug: LiDAR hits were projected with the *latest* pose
instead of the pose *at scan time*; during turns walls appeared 15 cm off and the robot
replanned forever. Fix: odometry history + interpolation (`_pose_at`), plus a two-hit filter.

## 13. Networking — `physica_network`, `sdk/python`

Framing (magic + length + CRC) is what turns a TCP byte stream into messages; resync on the
magic recovers from garbage (`StreamDecoder`, fuzz-tested). Heartbeats detect a frozen client
that never closes its socket. Golden-frame tests in C++ and Python pin the wire format.
*Exercise:* write a client in another language from `docs/COMMUNICATION_PROTOCOL.md` alone.

## 14. Measuring honestly — `benchmarks/run_benchmarks.py`

Report distributions (p50/p99/max), not just means; state the environment; separate the
measurement process from what is measured (the SDK runs in its own process because GIL
contention inside the benchmark runner produced fake 2-second "network" gaps). And keep
concurrent experiments on separate `ROS_DOMAIN_ID`s — one benchmark in this project was
contaminated by a test running on the same domain.
