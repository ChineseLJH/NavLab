#!/usr/bin/env bash
# Workspace entry point for host and development container.
set -eo pipefail
cd "$(dirname "$0")"
export PYTHONDONTWRITEBYTECODE=1
export ROS_DOMAIN_ID="${NAVLAB_DOMAIN_ID:-168}"
registry=src/navlab_localization/navlab_localization/frontends.py
menu=src/navlab_bringup/scripts/mapping_menu.py
case "${1:-}" in
    "") exec python3 "$menu" ;;
    maps) shift; exec python3 "$menu" "${@:-list}" ;;
    localize)
        if [[ $# == 1 || $2 == -h || $2 == --help ]]; then
            echo '在线定位 · 需要同域前端发布 /lio/odom 和 /lio/cloud_body，默认 3D-BBS 全图搜索 + GICP 精配准'
            echo '  ./navlab.sh localize --ros-args -p map_id:=building_full/v001'
            echo '可选 -p bbs_config:=路径。显式传入 initial_map_odom 将跳过搜索，以下单位初值仅适合原点与朝向一致时'
            echo '  ./navlab.sh localize --ros-args -p map_id:=building_full/v001 -p method:=gicp -p initial_map_odom:="[0.0,0.0,0.0,0.0,0.0,0.0,1.0]"'
            echo '离线复测 · 独立前端归档，需要两次录制的真值。默认 3d_bbs，同起点可选 identity'
            echo '  ./navlab.sh localize --replay MAP QUERY OUTPUT [--init 3d_bbs|identity] [--bbs-config PATH] [--methods gicp vgicp ndt] [--stride 10]'
            exit 0
        fi ;;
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
    test)
        if [[ $# != 1 ]]; then echo 'Usage: ./navlab.sh test' >&2; exit 2; fi ;;
    simulation|record|follow|check-bag|backend|benchmark|report|prepare-backend) ;;
    -h|--help)
        echo 'NavLab · ./navlab.sh 打开建图、地图管理与定位菜单'
        echo '  操作手册见 docs/workflows.md'
        echo '  ./navlab.sh simulation [launch arguments...] | record NAME | follow | check-bag BAG'
        echo '  ./navlab.sh mapping --bag BAG --frontend FRONTEND [--backend rtabmap|glim|kiss_slam] [--refine hba]'
        echo '  ./navlab.sh mapping --archive RUN [--backend rtabmap] [--refine hba]'
        echo '  ./navlab.sh mapping --help  查看实时模式及其他参数'
        echo '  ./navlab.sh maps [list | runs [关键词 ...]]'
        echo '  ./navlab.sh maps export RUN NAME [--allow-partial]'
        echo '  ./navlab.sh maps {info|check|view} NAME[/v001]'
        echo '  ./navlab.sh localize --help  在线定位与离线复测'
        echo '  ./navlab.sh view [RUN]  默认打开最新完成的实验'
        python3 "$registry" "$1"
        echo '  ./navlab.sh prepare-backend [rtab|hba|glim_native|kiss_slam|all]'
        echo '  ./navlab.sh backend INPUT [--backend rtabmap | --native glim|kiss_slam] [--hba]'
        echo '  ./navlab.sh benchmark BAG [--stride 10] [--frames N] [--output DIR]'
        echo '  ./navlab.sh report BENCHMARK_DIR'
        echo '  ./navlab.sh test  在 Jazzy 容器内运行工程和独立实验的单元测试'
        echo '  ROS 域默认 168，根脚本可用 NAVLAB_DOMAIN_ID 覆盖'
        exit 0 ;;
    *) library=$(python3 "$registry" "$1") ;;
esac
if [[ ! -f /.dockerenv || ! -f /opt/ros/jazzy/setup.bash ]]; then
    tty_args=()
    if [[ -t 0 && -t 1 ]]; then tty_args=(-it); fi
    # Older containers default to root even when the workspace belongs to the host user.
    exec docker exec "${tty_args[@]}" --user ubuntu -e HOME=/home/ubuntu \
        -e NAVLAB_REBUILD="${NAVLAB_REBUILD:-0}" -e NAVLAB_DOMAIN_ID="$ROS_DOMAIN_ID" \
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
case "$frontend" in
    test)
        # Refresh native libraries and installed configs before testing source changes.
        CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --base-paths src/navlab_*
        source install/setup.bash
        exec bash src/navlab_bringup/scripts/test_workspace.sh ;;
    localize)
        loc_prefix=install/navlab_localization
        if [[ ! -x $loc_prefix/lib/navlab_localization/localization_node ||
              ! -f $loc_prefix/lib/libnavlab_registration.so ||
              ! -f $loc_prefix/lib/libnavlab_bbs.so ||
              ! -f $loc_prefix/share/navlab_localization/config/bbs.yaml ||
              ! -f $loc_prefix/share/navlab_localization/config/registration.yaml ||
              ${NAVLAB_REBUILD:-0} == 1 ]]; then
            CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --base-paths src/navlab_* --packages-up-to navlab_localization
        fi
        source install/setup.bash
        if [[ $1 == --replay ]]; then
            shift
            exec python3 src/navlab_localization/benchmark/run.py "$@"
        fi
        exec "$loc_prefix/lib/navlab_localization/localization_node" "$@" ;;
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
