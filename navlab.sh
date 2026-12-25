#!/usr/bin/env bash
# Workspace entry point for host and development container.
set -eo pipefail
cd "$(dirname "$0")"
registry=src/navlab_localization/navlab_localization/frontends.py
case "${1:-}" in
    "") exec python3 src/navlab_bringup/scripts/mapping_menu.py ;;
    view|backend|benchmark|report|prepare-backend) ;;
    -h|--help)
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
if [[ $frontend == benchmark || $frontend == report ]]; then
    export PYTHONPATH="$PWD/src/navlab_mapping:$PWD/src/navlab_evaluation:${PYTHONPATH:-}"
    exec python3 src/navlab_bringup/scripts/benchmark.py "$frontend" "$@"
fi
if [[ $frontend == backend ]]; then
    export PYTHONPATH="$PWD/src/navlab_mapping:${PYTHONPATH:-}"
    exec python3 -m navlab_mapping.offline "$@"
fi
export ROS_DOMAIN_ID="${NAVLAB_DOMAIN_ID:-168}"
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
    if [[ $# -gt 1 ]]; then echo "Usage: ./navlab.sh view [run directory]" >&2; exit 2; fi
    folder=${1:-}
    if [[ -z $folder ]]; then
        for map in data/*/*/map.pcd; do
            if [[ -s $map && ( -z $folder || $map -nt $folder/map.pcd ) ]]; then folder=${map%/*}; fi
        done
    fi
    if [[ ! -s "$folder/map.pcd" ]]; then echo "No saved map.pcd found" >&2; exit 1; fi
    exec ros2 launch navlab_bringup mapping.launch.py "view_folder:=$folder"
fi
exec ros2 launch navlab_bringup mapping.launch.py "frontend:=$frontend" "$@"
