#!/usr/bin/env bash
# Run the same checks as .github/workflows/ci.yml, locally, in the ROS environment.
#   scripts/ros_shell.sh scripts/ci_local.sh            # everything (incl. headless Gazebo, ~8 min)
#   PHYSICA_SKIP_SIM_TESTS=1 scripts/ros_shell.sh scripts/ci_local.sh   # skip Gazebo tests
# Uses ROS_DOMAIN_ID 77 by default so it cannot talk to a stack running on domain 0.
set -eo pipefail
export ROS_DOMAIN_ID="${CI_ROS_DOMAIN_ID:-77}" GZ_IP=127.0.0.1
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/jazzy/setup.bash
cd "$REPO/ros2_ws"
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo 2>&1 | tail -3
source install/setup.bash
rm -rf build/*/test_results build/*/pytest.xml
PYTEST_ARGS=()
# Gazebo tests are the test_sim_* launch tests; deselect them by name (a module-level skip
# would abort collection of the whole package).
[ "${PHYSICA_SKIP_SIM_TESTS:-0}" = "1" ] && PYTEST_ARGS=(--pytest-args -k "not test_sim_")
colcon test --event-handlers console_cohesion+ "${PYTEST_ARGS[@]}" > "$REPO/ros2_ws/log/ci_test_output.log" 2>&1 || true
"$REPO/scripts/stop_sim.sh"
colcon test-result --verbose | tail -25
RESULT=$(colcon test-result | tail -1)
cd "$REPO/sdk/python" && python3 -m pytest -q tests | tail -1
cd "$REPO/backend" && python3 -m pytest -q tests | tail -1
echo "ROS: $RESULT"
case "$RESULT" in *"0 errors, 0 failures"*) echo "CI: PASS";; *) echo "CI: FAIL"; exit 1;; esac
