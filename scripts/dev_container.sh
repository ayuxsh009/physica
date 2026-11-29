#!/usr/bin/env bash
# Create (once) and start a long-lived dev container "physica-dev" with ROS 2 Jazzy, Gazebo
# Harmonic and all project dependencies installed into its writable layer.
#
# Why not `podman build docker/Containerfile`? Committing the ~2.5 GB layer needs 2-3x that
# in temporary space; on the low-disk dev machine that failed. Installing into a running
# container avoids the commit. CI uses docker/Containerfile.
set -euo pipefail
# Optional separate podman store (e.g. on a data partition): used when the config exists.
# See docs/INSTALLATION.md, Part F.
PHYSICA_STORAGE_CONF="${PHYSICA_STORAGE_CONF:-$HOME/.config/physica/storage.conf}"
if [ -f "$PHYSICA_STORAGE_CONF" ]; then
  export CONTAINERS_STORAGE_CONF="$PHYSICA_STORAGE_CONF"
fi
ENGINE="${CONTAINER_ENGINE:-$(command -v podman || command -v docker)}"
NAME="${PHYSICA_CONTAINER:-physica-dev}"
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

if "$ENGINE" container exists "$NAME" 2>/dev/null; then
  "$ENGINE" start "$NAME" >/dev/null
  echo "$NAME started"
  exit 0
fi
IMAGE=localhost/physica-dev:jazzy
if "$ENGINE" image exists "$IMAGE" 2>/dev/null; then
  # Prebuilt image (podman build -t localhost/physica-dev:jazzy -f docker/Containerfile docker/)
  "$ENGINE" run -d --name "$NAME" --network host --ipc host --security-opt label=disable \
    -v "$REPO":/physica -w /physica "$IMAGE" sleep infinity
  echo "$NAME ready (from $IMAGE)"
  exit 0
fi
"$ENGINE" run -d --name "$NAME" --network host --ipc host --security-opt label=disable \
  -v "$REPO":/physica -w /physica docker.io/library/ros:jazzy-ros-base sleep infinity
"$ENGINE" exec "$NAME" bash -c '
  set -e
  export DEBIAN_FRONTEND=noninteractive
  apt-get update -qq
  apt-get install -y -qq --no-install-recommends \
    ros-jazzy-ros-gz ros-jazzy-gz-ros2-control ros-jazzy-ros2-control ros-jazzy-ros2-controllers \
    ros-jazzy-xacro ros-jazzy-robot-state-publisher ros-jazzy-rmw-cyclonedds-cpp \
    python3-opencv python3-numpy python3-psutil python3-matplotlib python3-yaml python3-pip \
    libegl1 libegl-mesa0 libgl1-mesa-dri mesa-utils iproute2 procps
  apt-get clean && rm -rf /var/lib/apt/lists/*
  pip3 install -q --no-cache-dir --break-system-packages \
    "fastapi==0.115.*" "uvicorn[standard]==0.32.*" "pydantic==2.*" "httpx==0.27.*" "onnxruntime==1.20.*"'
echo "$NAME ready"
