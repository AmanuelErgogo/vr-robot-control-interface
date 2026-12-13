#!/usr/bin/env bash
# Build only; no robot connection or motion.
set -euo pipefail
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
ws="$root/ros_ws"
if [[ "${ROS_VERSION:-}" != "1" ]]; then
  echo "Source a compatible ROS 1 setup.bash first." >&2
  exit 1
fi
command -v catkin_make >/dev/null || { echo "catkin_make missing" >&2; exit 1; }
endpoint="$ws/src/ROS-TCP-Endpoint"
revision=993d366b8900bf9f3d2da444fde64c0379b4dc7c
if [[ ! -e "$endpoint" ]]; then
  git clone https://github.com/AmanuelErgogo/ROS-TCP-Endpoint.git "$endpoint"
  git -C "$endpoint" checkout --detach "$revision"
fi
if [[ "$(git -C "$endpoint" rev-parse HEAD)" != "$revision" ]]; then
  echo "Existing endpoint revision differs; inspect manually." >&2
  exit 1
fi
cd "$ws"
catkin_make
echo "Build complete. Source $ws/devel/setup.bash in your ROS terminal."
