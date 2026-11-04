#!/usr/bin/env bash
# Build the ROS 2 workspace and run all tests. Run inside Ubuntu 24.04 + ROS 2 Jazzy
# (natively, or via scripts/ros_shell.sh scripts/build.sh).
set -eo pipefail
source /opt/ros/jazzy/setup.bash
cd "$(dirname "${BASH_SOURCE[0]}")/../ros2_ws"
set -u
colcon build --symlink-install --event-handlers console_cohesion+ \
  --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo
if [ "${SKIP_TESTS:-0}" != "1" ]; then
  colcon test --event-handlers console_cohesion+ --return-code-on-test-failure
  colcon test-result --verbose
fi
