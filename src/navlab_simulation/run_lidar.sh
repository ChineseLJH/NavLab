#!/usr/bin/env bash
set -e
cd "$(dirname "$0")"
source /opt/ros/jazzy/setup.bash
plugin_dir="$PWD/../../install/navlab_simulation/lib"
if [[ ! -f "$plugin_dir/libnavlab_imu.so" || ! -f "$plugin_dir/libnavlab_motion.so" ]]; then
    echo "Build navlab_simulation before starting the simulator." >&2
    exit 1
fi
export GZ_SIM_SYSTEM_PLUGIN_PATH="$plugin_dir:${GZ_SIM_SYSTEM_PLUGIN_PATH:-}"
export GZ_SIM_RESOURCE_PATH="$PWD/models:${GZ_SIM_RESOURCE_PATH:-}"
export NAVLAB_IMU_PROFILE="${NAVLAB_IMU_PROFILE:-noisy}"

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
setsid python3 scripts/lidar_mount.py &
pids+=("$!")
setsid ros2 run ros_gz_bridge parameter_bridge --ros-args -p config_file:="$PWD/config/bridge.yaml" &
pids+=("$!")
setsid rviz2 -d "$PWD/rviz/lidar.rviz" &
pids+=("$!")
wait -n "${pids[@]}"
