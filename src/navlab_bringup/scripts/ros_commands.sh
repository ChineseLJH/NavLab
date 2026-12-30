#!/usr/bin/env bash
# Internal dispatcher. navlab.sh passes the validated frontend library, or an empty string.
set -eo pipefail
library=$1
command=$2
shift 2
scripts=src/navlab_bringup/scripts

if [[ $command == prepare-backend ]]; then exec bash src/navlab_mapping/scripts/prepare_backend.sh "$@"; fi
source /opt/ros/jazzy/setup.bash
case "$command" in
    mapping) exec python3 "$scripts/mapping.py" "$@" ;;
    benchmark|report)
        export PYTHONPATH="$PWD/src/navlab_mapping:$PWD/src/navlab_evaluation:${PYTHONPATH:-}"
        exec python3 "$scripts/benchmark.py" "$command" "$@" ;;
    backend)
        export PYTHONPATH="$PWD/src/navlab_mapping:${PYTHONPATH:-}"
        exec python3 -m navlab_mapping.offline "$@" ;;
    test)
        # Refresh native libraries and installed configs before testing source changes.
        CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --base-paths src/navlab_*
        source install/setup.bash
        exec bash "$scripts/test_workspace.sh" ;;
    localize) exec bash "$scripts/run_localization.sh" "$@" ;;
    simulation|follow|record|record-preset|check-bag) exec bash "$scripts/run_simulation.sh" "$command" "$@" ;;
esac

# A direct frontend or saved-map preview uses the same launch file.
frontend=$command
if [[ ($frontend != view && ! -f install/navlab_simulation/lib/libnavlab_imu.so) ||
      ( $frontend != view && ! -x install/navlab_simulation/lib/navlab_simulation/lidar_mount ) ||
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
