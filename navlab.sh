#!/usr/bin/env bash
# Workspace entry point for host and development container.
set -eo pipefail
cd "$(dirname "$0")"
registry=src/navlab_localization/navlab_localization/frontends.py
menu=src/navlab_bringup/scripts/mapping_menu.py
case "${1:-}" in
    "") exec python3 "$menu" ;;
    maps) shift; exec python3 "$menu" "${@:-list}" ;;
    view)
        if [[ $# == 1 ]]; then exec python3 "$menu" --latest-run; fi
        if [[ $# != 2 ]]; then echo "Usage: ./navlab.sh view [run directory]" >&2; exit 2; fi
        ;;
    mapping)
        for option in "$@"; do
            case "$option" in
                -h|--help|--dry-run) shift; exec python3 src/navlab_bringup/scripts/mapping.py "$@" ;;
            esac
        done ;;
    simulation|record|follow|check-bag|backend|benchmark|report|prepare-backend) ;;
    -h|--help)
        echo 'NavLab · ./navlab.sh 打开建图与地图管理菜单'
        echo '  ./navlab.sh simulation [launch arguments...] | record NAME | follow | check-bag BAG'
        echo '  ./navlab.sh mapping --bag BAG --frontend FRONTEND [--backend rtabmap|glim|kiss_slam] [--refine hba]'
        echo '  ./navlab.sh mapping --archive RUN [--backend rtabmap] [--refine hba]'
        echo '  ./navlab.sh mapping --help  查看实时模式及其他参数'
        echo '  ./navlab.sh maps [list | runs [关键词 ...]]'
        echo '  ./navlab.sh maps export RUN NAME [--allow-partial]'
        echo '  ./navlab.sh maps {info|check|view} NAME[/v001]'
        echo '  ./navlab.sh view [RUN]  默认打开最新完成的实验'
        python3 "$registry" "$1"
        echo '  ./navlab.sh prepare-backend [rtab|hba|glim_native|kiss_slam|all]'
        echo '  ./navlab.sh backend INPUT [--backend rtabmap | --native glim|kiss_slam] [--hba]'
        echo '  ./navlab.sh benchmark BAG [--stride 10] [--frames N] [--output DIR]'
        echo '  ./navlab.sh report BENCHMARK_DIR'
        exit 0 ;;
    *) library=$(python3 "$registry" "$1") ;;
esac
if [[ ! -f /.dockerenv || ! -f /opt/ros/jazzy/setup.bash ]]; then
    tty_args=()
    if [[ -t 0 && -t 1 ]]; then tty_args=(-it); fi
    exec docker exec "${tty_args[@]}" -e NAVLAB_REBUILD="${NAVLAB_REBUILD:-0}" -e NAVLAB_DOMAIN_ID="${NAVLAB_DOMAIN_ID:-168}" \
        -w /workspace lidar-simulation bash navlab.sh "$@"
fi
frontend="$1"
shift
if [[ $frontend == prepare-backend ]]; then exec bash src/navlab_mapping/scripts/prepare_backend.sh "$@"; fi
source /opt/ros/jazzy/setup.bash
if [[ $frontend == mapping ]]; then
    exec python3 src/navlab_bringup/scripts/mapping.py "$@"
fi
if [[ $frontend == benchmark || $frontend == report ]]; then
    export PYTHONPATH="$PWD/src/navlab_mapping:$PWD/src/navlab_evaluation:${PYTHONPATH:-}"
    exec python3 src/navlab_bringup/scripts/benchmark.py "$frontend" "$@"
fi
if [[ $frontend == backend ]]; then
    export PYTHONPATH="$PWD/src/navlab_mapping:${PYTHONPATH:-}"
    exec python3 -m navlab_mapping.offline "$@"
fi
export ROS_DOMAIN_ID="${NAVLAB_DOMAIN_ID:-168}"
case "$frontend" in
    simulation|follow|record|check-bag)
        export FASTRTPS_DEFAULT_PROFILES_FILE="${FASTRTPS_DEFAULT_PROFILES_FILE:-$PWD/src/navlab_bringup/config/fastdds.xml}"
        if [[ $frontend == check-bag ]]; then
            exec python3 src/navlab_simulation/test/check_bag.py "$@"
        fi
        if [[ $frontend == record ]]; then
            if [[ $# != 1 || ! $1 =~ ^[[:alnum:]_][[:alnum:]_-]*$ || -e bags/$1 ]]; then
                echo '请指定未占用的录包名称' >&2; exit 2
            fi
            mkdir -p bags
            exec ros2 bag record --use-sim-time -s mcap -o "bags/$1" \
                --qos-profile-overrides-path src/navlab_simulation/config/record_qos.yaml \
                --topics /clock /tf /ground_truth/odom /lidar/points /lidar/imu /cmd_vel
        fi
        if [[ ! -x install/navlab_simulation/lib/navlab_simulation/follow_waypoints || ${NAVLAB_REBUILD:-0} == 1 ]]; then
            colcon build --base-paths src/navlab_simulation
        fi
        source install/setup.bash
        if [[ $frontend == follow ]]; then
            exec ros2 run navlab_simulation follow_waypoints --ros-args -p use_sim_time:=true
        fi
        exec ros2 launch navlab_simulation simulation.launch.py "$@" ;;
esac
if [[ ($frontend != view && ! -f install/navlab_simulation/lib/libnavlab_imu.so) ||
      ! -x install/navlab_mapping/lib/navlab_mapping/saved_map ||
      ! -x install/navlab_localization/lib/navlab_localization/frontend_node ||
      ! -x install/navlab_bringup/lib/navlab_bringup/bag_source ||
      ( $frontend != view && ! -f install/navlab_localization/lib/$library ) ||
      ${NAVLAB_REBUILD:-0} == 1 ]]; then
    CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --base-paths src/navlab_* --packages-up-to navlab_bringup
fi
if [[ $frontend == glim && ! -f install/navlab_localization/lib/$library ]]; then
    echo "GLIM GPU requires a dev container built with ENABLE_GLIM=1. Rebuild the container and run with NAVLAB_REBUILD=1." >&2
    exit 1
fi
source install/setup.bash
if [[ $frontend == view ]]; then
    folder=$1
    if [[ ! -s "$folder/map.pcd" ]]; then echo "No saved map.pcd found" >&2; exit 1; fi
    exec ros2 launch navlab_bringup mapping.launch.py "view_folder:=$folder"
fi
exec ros2 launch navlab_bringup mapping.launch.py "frontend:=$frontend" "$@"
