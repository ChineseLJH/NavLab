#!/usr/bin/env bash
# Workspace entry point for host and development container.
set -eo pipefail
cd "$(dirname "$0")"
export PYTHONDONTWRITEBYTECODE=1
export ROS_DOMAIN_ID="${NAVLAB_DOMAIN_ID:-168}"

case "${1:-}" in
    --lang)
        NAVLAB_LANG=${2:-}
        shift
        if (( $# )); then shift; fi ;;
    --lang=*) NAVLAB_LANG=${1#*=}; shift ;;
    *)
        if [[ -z ${NAVLAB_LANG:-} ]]; then
            case "${LC_ALL:-${LC_MESSAGES:-${LANG:-}}}" in
                zh|zh_*|zh.*|zh-*) NAVLAB_LANG=zh ;;
                *) NAVLAB_LANG=en ;;
            esac
        fi ;;
esac
if [[ $NAVLAB_LANG != en && $NAVLAB_LANG != zh ]]; then
    echo 'Invalid language / 语言无效 · ./navlab.sh --lang {en|zh} [command]' >&2
    exit 2
fi
export NAVLAB_LANG

scripts=src/navlab_bringup/scripts
menu=$scripts/mapping_menu.py
# Local commands must also work on hosts without ROS or a running container.
case "${1:-}" in
    "") exec python3 "$menu" ;;
    -h|--help) exec python3 "$scripts/cli_help.py" ;;
    prepare-scene) shift; exec python3 src/navlab_simulation/scripts/prepare_scene.py "$@" ;;
    record-preset)
        if [[ $# == 1 ]]; then exec python3 experiments/forward_lidar/presets.py --list; fi
        for option in "${@:2}"; do
            case "$option" in
                -h|--help|--list|--dry-run) shift; exec python3 experiments/forward_lidar/presets.py "$@" ;;
            esac
        done ;;
    maps) shift; exec python3 "$menu" "${@:-list}" ;;
    floors)
        shift
        if [[ $# == 0 || $1 == -h || $1 == --help ]]; then
            exec python3 "$scripts/cli_help.py" floors
        fi
        root=${NAVLAB_PCT_ROOT:-data/navigation/20261230_pct}
        py="$root/venv/bin/python"
        if [[ ! -x $py || ! -f $root/astar.so || ! -f $root/deps/pct/tomography/scripts/tomogram.py ]]; then
            if [[ $NAVLAB_LANG == zh ]]; then
                echo "缺少 PCT 实验环境 · $root，见 ./navlab.sh floors --help" >&2
            else
                echo "Missing PCT environment at $root. See ./navlab.sh floors --help" >&2
            fi
            exit 2
        fi
        export CUPY_CACHE_DIR="${CUPY_CACHE_DIR:-$root/cupy_cache}"
        exec "$py" experiments/traversability/auto_floors.py --root "$root" --plot "$@" ;;
    localize)
        if [[ $# == 1 || $2 == -h || $2 == --help ]]; then
            exec python3 "$scripts/cli_help.py" localize
        fi ;;
    view)
        if [[ $# == 1 ]]; then exec python3 "$menu" --latest-run; fi
        if [[ $# != 2 ]]; then echo "Usage: ./navlab.sh view [run directory]" >&2; exit 2; fi
        ;;
    mapping)
        for option in "$@"; do
            case "$option" in
                -h|--help|--dry-run) shift; exec python3 "$scripts/mapping.py" "$@" ;;
            esac
        done ;;
    test)
        if [[ $# != 1 ]]; then echo 'Usage: ./navlab.sh test' >&2; exit 2; fi ;;
    simulation|record|follow|check-bag|backend|benchmark|report|prepare-backend) ;;
    *) library=$(python3 src/navlab_localization/navlab_localization/frontends.py "$1") ;;
esac

if [[ ! -f /.dockerenv || ! -f /opt/ros/jazzy/setup.bash ]]; then
    tty_args=()
    if [[ -t 0 && -t 1 ]]; then tty_args=(-it); fi
    # Older containers default to root even when the workspace belongs to the host user.
    exec docker exec "${tty_args[@]}" --user ubuntu -e HOME=/home/ubuntu \
        -e NAVLAB_REBUILD="${NAVLAB_REBUILD:-0}" -e NAVLAB_DOMAIN_ID="$ROS_DOMAIN_ID" \
        -e NAVLAB_LANG="$NAVLAB_LANG" \
        -w /workspace lidar-simulation bash navlab.sh "$@"
fi

exec bash "$scripts/ros_commands.sh" "${library:-}" "$@"
