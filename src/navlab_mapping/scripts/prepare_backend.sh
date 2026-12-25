#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/../../.."
source /opt/ros/jazzy/setup.bash
case "${1:-all}" in
  kiss_slam) exec bash src/navlab_mapping/scripts/prepare_kiss.sh ;;
  all|rtab|hba|glim_native) target=${1:-all} ;;
  *) echo 'Usage: prepare_backend.sh [rtab|hba|glim_native|kiss_slam|all]' >&2; exit 2 ;;
esac
if [[ $target == all || $target == rtab ]]; then
  cmake -S src/third_party/rtabmap -B build/navlab_rtab -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_CXX_FLAGS_RELEASE="-O1 -DNDEBUG" -DWITH_QT=OFF -DBUILD_APP=OFF -DBUILD_TOOLS=OFF \
    -DBUILD_EXAMPLES=OFF -DBUILD_PERF_TESTS=OFF -DWITH_GTSAM=OFF -DWITH_G2O=OFF -DWITH_TORO=ON \
    -DWITH_OCTOMAP=OFF -DWITH_PYTHON=OFF -DWITH_FREENECT=OFF -DWITH_OPENNI2=OFF -DWITH_OPENNI=OFF
  cmake --build build/navlab_rtab --target rtabmap_core -j "${CMAKE_BUILD_PARALLEL_LEVEL:-4}"
fi
cmake -S src/navlab_mapping/native -B build/navlab_offline
cmake --build build/navlab_offline --target "$target" -j2
