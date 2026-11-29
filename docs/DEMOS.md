# Demos

All commands assume the ROS environment: prefix them with `scripts/ros_shell.sh` on a
non-Ubuntu host. Add `headless:=true` when there is no display (the dashboard and RViz-free
2D view work either way). Every demo below was run during development; the measured outcome is
given.

Start the dashboard backend once (separate terminal) to watch any demo at http://localhost:8000:

```bash
scripts/ros_shell.sh bash -c 'cd backend && PHYSICA_BRIDGE=ros python3 -m uvicorn physica_backend.app:app --host 127.0.0.1 --port 8000'
```

## 1. Manual driving with the safety layer

```bash
ros2 launch physica_bringup full.launch.py world:=arena
```
Dashboard → Robot Control → mode MANUAL → hold W (or the arrow pad). Drive at box_1: the
safety level goes LIMITED (slowdown below 0.9 m) then BLOCKED; the robot stops ~0.15 m before
the box while you keep pressing forward; rotation and reverse still work. Press E-STOP; type
RESET to clear. *Automated equivalent:* `test_sim_drive_launch.py` (robot front stopped at
x = 1.55 m, box face at 1.70 m; e-stop coasting 0.4–1.7 cm).

## 2. Autonomous navigation across the warehouse

```bash
ros2 launch physica_bringup full.launch.py world:=warehouse
ros2 action send_goal --feedback /physica/navigate_to_goal physica_interfaces/action/NavigateToGoal \
  "{goal: {x: 8.5, y: 3.0}, tolerance: 0.25}"
```
or click the goal on the dashboard's Live Environment map (shift-click adds mission
waypoints). Measured: ~20 m in 53–74 s, final ground-truth error 0.20 m (tolerance 0.25 m),
odometry error 6–12 mm.

## 3. Avoiding an obstacle that is not on the map

(On a ROS domain other than 0, first `export GZ_PARTITION=physica_d$ROS_DOMAIN_ID`: each domain
gets its own Gazebo partition so parallel simulations do not exchange topics.)

```bash
ros2 launch physica_bringup full.launch.py world:=arena
ros2 run ros_gz_sim create -world arena -name surprise -x 1.8 -y -0.75 -z 0.25 -string \
  '<sdf version="1.9"><model name="surprise"><static>true</static><link name="l"><collision name="c"><geometry><box><size>0.6 0.6 0.5</size></box></geometry></collision><visual name="v"><geometry><box><size>0.6 0.6 0.5</size></box></geometry></visual></link></model></sdf>'
ros2 action send_goal /physica/navigate_to_goal physica_interfaces/action/NavigateToGoal "{goal: {x: 3.6, y: -1.5}}"
```
The first plan goes straight through the unknown box; the LiDAR layer marks it, the FSM goes
NAVIGATING → AVOIDING_OBSTACLE → PLANNING and the new path goes around. Measured: goal
reached (0.20 m), minimum clearance robot-centre to box surface 0.30 m.

## 4. Follow a coloured target

```bash
ros2 launch physica_bringup full.launch.py world:=arena
ros2 topic pub --once /physica/autonomy/follow_target std_msgs/msg/String "{data: red}"
```
(or the "red" button on Robot Control). SEARCHING (rotate) → TRACKING_TARGET → approach to
~0.9 m. Measured: target found after 1.4 s, reached in 12.9 s; LiDAR-fused distance 1.22 m vs
1.30 m true. For a moving target use `world:=object_tracking` (the red cylinder is driven by
Gazebo's TrajectoryFollower; this world has not been part of the automated tests).

## 5. External control over the network (no ROS on the client)

```bash
ros2 launch physica_bringup full.launch.py world:=arena
python3 sdk/python/examples/drive_square.py          # any Python >= 3.8, no ROS needed
python3 sdk/python/examples/teleop_keyboard.py       # interactive
```
Measured: 1 m square, back within 5 cm of the start (ground truth); 267 UDP telemetry packets;
RTT 0.15 ms. Kill the client with `kill -STOP <pid>`: the robot stops after the command TTL and
the gateway closes the session after 2 s.

## 6. Benchmarks

```bash
python3 benchmarks/run_benchmarks.py           # ~8 min, writes benchmarks/results/<time>/report.md
```
See `docs/BENCHMARKS.md`.

## 7. YOLOX-Nano detector (stretch)

```bash
ros2_ws/src/physica_perception/scripts/download_yolox_nano.sh   # 3.5 MB, Apache-2.0
colcon build --packages-select physica_perception               # installs the model
ros2 launch physica_bringup full.launch.py world:=arena detector:=both
```
Verified: model loads, 16.6 ms per 320×240 frame on CPU, decode/NMS unit-tested. **Not
verified:** useful detections in the simulated worlds — they contain no COCO-class objects
(PLAN risk R6). The colour detector is the reliable path for the demos.
