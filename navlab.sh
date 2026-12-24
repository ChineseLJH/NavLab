#!/usr/bin/env bash
# Workspace entry point for host and development container.
set -eo pipefail
cd "$(dirname "$0")"
case "${1:-}" in
    "") exec python3 src/navlab_bringup/scripts/mapping_menu.py ;;
    kiss_icp|fastlio2|pointlio|view) ;;
    -h|--help) echo "Usage: ./navlab.sh [kiss_icp|fastlio2|pointlio [launch arguments...]] or ./navlab.sh view [run directory]"; exit 0 ;;
    *) echo "Unknown frontend: $1" >&2; exit 2 ;;
esac
if [[ ! -f /.dockerenv || ! -f /opt/ros/jazzy/setup.bash ]]; then
    tty_args=()
    if [[ -t 0 && -t 1 ]]; then tty_args=(-it); fi
    exec docker exec "${tty_args[@]}" -e NAVLAB_REBUILD="${NAVLAB_REBUILD:-0}" -e NAVLAB_DOMAIN_ID="${NAVLAB_DOMAIN_ID:-168}" \
        -w /workspace lidar-simulation bash navlab.sh "$@"
fi
frontend="$1"
shift
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID="${NAVLAB_DOMAIN_ID:-168}"
if [[ ($frontend != view && ! -f install/navlab_simulation/lib/libnavlab_imu.so) ||
      ! -x install/navlab_mapping/lib/navlab_mapping/saved_map ||
      ! -x install/navlab_localization/lib/navlab_localization/frontend_node ||
      ! -x install/navlab_bringup/lib/navlab_bringup/bag_source ||
      ( $frontend == fastlio2 && ! -f install/navlab_localization/lib/libnavlab_fastlio.so ) ||
      ( $frontend == pointlio && ! -f install/navlab_localization/lib/libnavlab_pointlio.so ) ||
      ${NAVLAB_REBUILD:-0} == 1 ]]; then
    CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --base-paths src/navlab_* --packages-up-to navlab_bringup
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
