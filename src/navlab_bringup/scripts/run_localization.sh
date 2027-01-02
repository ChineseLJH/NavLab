#!/usr/bin/env bash
# Online node and offline replay require the same registration libraries.
set -eo pipefail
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
    export PYTHONPATH="$PWD/src/navlab_mapping:${PYTHONPATH:-}"
    exec python3 src/navlab_localization/benchmark/run.py "$@"
fi
exec "$loc_prefix/lib/navlab_localization/localization_node" "$@"
