# Testing

| Layer | Framework | Where | Needs |
|---|---|---|---|
| C++ libraries | GoogleTest | `ros2_ws/src/*/test/*.cpp` | nothing (no ROS graph) |
| Python libraries | pytest | `physica_{perception,autonomy,simulation,bringup}/test`, `sdk/python/tests`, `backend/tests` | nothing |
| URDF | pytest + xacro | `physica_description/test` | xacro |
| ROS integration | launch_testing | `physica_bringup/test/test_*_launch.py` | built workspace |
| Simulation | launch_testing + headless Gazebo | `test_sim_*_launch.py` | Gazebo Harmonic (EGL software rendering is enough) |

## Running

```bash
scripts/ros_shell.sh scripts/ci_local.sh                         # everything (~10–15 min)
PHYSICA_SKIP_SIM_TESTS=1 scripts/ros_shell.sh scripts/ci_local.sh   # without Gazebo (~2 min)
scripts/ros_shell.sh bash -c 'cd ros2_ws && launch_test src/physica_bringup/test/test_sim_navigation_launch.py'
```

`ci_local.sh` uses `ROS_DOMAIN_ID=77`. **Never run two ROS experiments on the same domain at the
same time**: nodes with the same names and topics will talk to each other (this happened once
during development and contaminated a benchmark).

## Integration / failure tests and what they prove

| Test | Proves |
|---|---|
| `test_pubsub_launch` | Python publisher → C++ subscriber, no lost messages; fails if the publisher is removed |
| `test_pipeline_launch` | mode arbitration, source rejection, e-stop latch + `RESET` confirmation, command watchdog (no simulator) |
| `test_gateway_launch` | SDK → C++ gateway → pipeline; UDP telemetry; frozen client → robot stops (TTL) and session closed (2 s); network ESTOP |
| `test_failure_modes_launch` | LiDAR loss → FAULT + stop; recovery; obstacle → BLOCKED but rotation allowed; `safety_controller` killed → driver stops wheels in 0.3 s |
| `test_sim_drive_launch` | real Gazebo: odometry vs ground truth, safety stops before a box, reverse allowed, e-stop, reset |
| `test_sim_navigation_launch` | A* + FollowPath across the warehouse (~20 m) with full perception load; judged on ground truth |
| `test_sim_avoidance_launch` | obstacle spawned at runtime that is **not** in the map: detected, replanned around, goal reached, no contact |
| `test_sim_follow_launch` | colour detection + LiDAR fusion + target following to ~1 m |

Tests are judged on simulator ground truth where possible, not on the robot's own estimate.

## CI

`.github/workflows/ci.yml` mirrors `ci_local.sh` (Ubuntu 24.04 runner, `ros-tooling/setup-ros`,
headless Gazebo with software rendering) plus a dashboard build job. It passes on GitHub
(Ubuntu 24.04 runner, ~8 min including the Gazebo tests). Failing tests are reported as job
annotations.
