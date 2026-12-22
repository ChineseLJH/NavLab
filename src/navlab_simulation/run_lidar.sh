#!/usr/bin/env bash
set -e
cd "$(dirname "$0")"
source /opt/ros/jazzy/setup.bash

# Stop only this demo's process groups when RViz closes.
pids=()
cleanup() {
  for pid in "${pids[@]}"; do
    kill -INT -- "-$pid" 2>/dev/null || true
  done
}
trap cleanup EXIT
trap 'exit 130' INT TERM
setsid gz sim -r worlds/building_full.sdf &
pids+=("$!")
setsid ros2 run ros_gz_bridge parameter_bridge --ros-args -p config_file:="$PWD/config/bridge.yaml" &
pids+=("$!")
setsid rviz2 -d "$PWD/rviz/lidar.rviz" &
pids+=("$!")
wait -n "${pids[@]}"
