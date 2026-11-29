#!/usr/bin/env bash
# Run a command (or an interactive shell) in the ROS 2 Jazzy / Ubuntu 24.04 environment
# with this repository at /physica. For hosts that are not Ubuntu 24.04 (e.g. Fedora).
#
#   scripts/ros_shell.sh                       # interactive shell
#   scripts/ros_shell.sh scripts/build.sh      # build + test
#
# Uses, in order of preference:
#   1. a running container named $PHYSICA_CONTAINER (default physica-dev; see scripts/dev_container.sh)
#   2. image $PHYSICA_IMAGE (default localhost/physica-dev:jazzy if built, else ros:jazzy-ros-base)
set -euo pipefail

REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
# Optional separate podman store (e.g. on a data partition): used when the config exists.
# See docs/INSTALLATION.md, Part F.
PHYSICA_STORAGE_CONF="${PHYSICA_STORAGE_CONF:-$HOME/.config/physica/storage.conf}"
if [ -f "$PHYSICA_STORAGE_CONF" ]; then
  export CONTAINERS_STORAGE_CONF="$PHYSICA_STORAGE_CONF"
fi
ENGINE="${CONTAINER_ENGINE:-$(command -v podman || command -v docker)}"
CONTAINER="${PHYSICA_CONTAINER:-physica-dev}"

tty_flags=(-i)
[ -t 0 ] && [ -t 1 ] && tty_flags=(-it)

INNER='source /opt/ros/jazzy/setup.bash; [ -f ros2_ws/install/setup.bash ] && source ros2_ws/install/setup.bash; if [ $# -eq 0 ]; then exec bash; else exec "$@"; fi'

if [ -z "${PHYSICA_IMAGE:-}" ] && [ "$("$ENGINE" inspect -f '{{.State.Running}}' "$CONTAINER" 2>/dev/null)" = "true" ]; then
  exec "$ENGINE" exec "${tty_flags[@]}" -w /physica -e ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}" -e PHYSICA_SKIP_SIM_TESTS="${PHYSICA_SKIP_SIM_TESTS:-0}" \
    "$CONTAINER" bash -c "$INNER" bash "$@"
fi

DEFAULT_IMAGE=localhost/physica-dev:jazzy
"$ENGINE" image exists "$DEFAULT_IMAGE" 2>/dev/null || DEFAULT_IMAGE=docker.io/library/ros:jazzy-ros-base
IMAGE="${PHYSICA_IMAGE:-$DEFAULT_IMAGE}"

# --network host: DDS discovery between containers / host processes.
# label=disable: don't relabel the user's checkout for SELinux.
exec "$ENGINE" run --rm "${tty_flags[@]}" \
  --network host --ipc host \
  --security-opt label=disable \
  -e ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}" -e PHYSICA_SKIP_SIM_TESTS="${PHYSICA_SKIP_SIM_TESTS:-0}" \
  -v "$REPO":/physica -w /physica \
  "$IMAGE" bash -c "$INNER" bash "$@"
