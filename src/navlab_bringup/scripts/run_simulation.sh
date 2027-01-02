#!/usr/bin/env bash
# Start one stage of recording, in the ROS environment set up by ros_commands.sh.
set -eo pipefail
command=$1
shift
export FASTRTPS_DEFAULT_PROFILES_FILE="${FASTRTPS_DEFAULT_PROFILES_FILE:-$PWD/src/navlab_bringup/config/fastdds.xml}"
if [[ $command == check-bag ]]; then
    exec python3 src/navlab_simulation/test/check_bag.py "$@"
fi
if [[ $command == record ]]; then
    if [[ $# != 1 || ! $1 =~ ^[[:alnum:]_][[:alnum:]_-]*$ || -e bags/$1 ]]; then
        if [[ $NAVLAB_LANG == zh ]]; then
            echo '请指定未占用的录包名称' >&2
        else
            echo 'Specify a valid, unused bag name' >&2
        fi
        exit 2
    fi
    mkdir -p bags
    exec ros2 bag record --use-sim-time -s mcap -o "bags/$1" \
        --qos-profile-overrides-path src/navlab_simulation/config/record_qos.yaml \
        --topics /clock /tf /ground_truth/odom /lidar/points /lidar/imu /cmd_vel
fi
# CMake copies scripts and launch files with second-resolution timestamps.
sim=src/navlab_simulation
prefix=install/navlab_simulation
share=$prefix/share/navlab_simulation
if [[ ! -x $prefix/lib/navlab_simulation/follow_waypoints ||
      ! -x $prefix/lib/navlab_simulation/lidar_mount ||
      $sim/src/motion_system.cpp -nt $prefix/lib/libnavlab_motion.so ||
      ${NAVLAB_REBUILD:-0} == 1 ]] ||
   ! cmp -s "$sim/scripts/follow_waypoints.py" "$prefix/lib/navlab_simulation/follow_waypoints" ||
   ! cmp -s "$sim/config/platform.yaml" "$share/config/platform.yaml" ||
   ! cmp -s "$sim/launch/simulation.launch.py" "$share/launch/simulation.launch.py"; then
    colcon build --base-paths src/navlab_simulation
fi
source install/setup.bash
if [[ $command == record-preset ]]; then
    python3 src/navlab_simulation/scripts/prepare_scene.py --check
    exec python3 experiments/forward_lidar/presets.py "$@"
fi
if [[ $command == follow ]]; then
    exec ros2 run navlab_simulation follow_waypoints --ros-args -p use_sim_time:=true
fi
exec ros2 launch navlab_simulation simulation.launch.py "$@"
