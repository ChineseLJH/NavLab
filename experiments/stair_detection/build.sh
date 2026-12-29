#!/usr/bin/env bash
# Build the original standalone core, outside the NavLab source tree.
set -eo pipefail
test "$#" -eq 2 || { echo "Usage: bash build.sh UPSTREAM NEW_BUILD_DIR"; exit 2; }
src=$(realpath "$1")
out=$(realpath -m "$2")
here=$(dirname "$(realpath "$0")")
rev=e403fbc6dc31a83c153a66d0c80457c5f5b25e1d
test "$(git -C "$src" rev-parse HEAD)" = "$rev"
git -C "$src" diff --exit-code HEAD -- staircase_perception
mkdir "$out"
source /opt/ros/jazzy/setup.bash
cd "$src/staircase_perception"
flags="-std=c++17 -fPIC -O2 -Iinclude $(pkg-config --cflags pcl_common pcl_filters pcl_io) $(printf -- "-I%s " /opt/ros/jazzy/include/*)"
for file in src/core/stair_detector.cpp src/utils/line_extraction/line*.cpp; do
    g++ $flags -c "$file" -o "$out/$(basename "$file").o"
done
g++ $flags -shared "$here/bridge.cpp" "$out"/*.cpp.o -o "$out/stair.so" $(pkg-config --libs pcl_filters pcl_io)
