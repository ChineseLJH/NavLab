#!/usr/bin/env bash
# Run from an initialized Jazzy workspace. Keep the adapter outside colcon.
set -euo pipefail

nav=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
case "${1:-}" in
    outdoor) trial=live ;;
    tower) trial=tower ;;
    *) echo "Usage: $0 {outdoor|tower} NEW_DIRECTORY [options]" >&2; exit 2 ;;
esac
shift
if [[ $# -eq 0 || $1 == -h || $1 == --help ]]; then
    exec python3 "$nav/$trial.py" --help
fi
if [[ -z ${ROS_DOMAIN_ID:-} || ${ROS_AUTOMATIC_DISCOVERY_RANGE:-} != LOCALHOST ]]; then
    echo 'Set a private ROS_DOMAIN_ID and ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST.' >&2
    exit 2
fi
out=$(realpath -m -- "$1")
shift
cd "$nav/../.."
build="$PWD/build/navlab_trial_plugins"
cmake -S "$nav/nav2_trial" -B "$build" -DCMAKE_BUILD_TYPE=Release
cmake --build "$build" -j2
export PYTHONPATH="$build${PYTHONPATH:+:$PYTHONPATH}"
export OPENBLAS_NUM_THREADS=1
python3 "$nav/$trial.py" "$out" "$@"
if [[ $trial == live ]]; then
    python3 "$nav/score_live.py" "$out" /datasets/Gazebo/models/legbot/BuildingFull/model.sdf
else
    python3 "$nav/score_tower.py" "$out"
fi
