#!/usr/bin/env bash
# Run from an isolated build directory containing deps/ and os/ (see report).
set -euo pipefail
src=$(realpath "$(dirname "$0")")
pct=deps/pct/planner/lib/src
mkdir -p include
ln -sfn ../deps/base-types/src include/base
ln -sfn ../deps/base-numeric/src include/numeric
ln -sfn ../deps/base-logging/src include/base-logging
ln -sfn ../deps/base-boost_serialization/src include/boost_serialization
ln -sfn ../deps/slam-maps/src include/maps
flags=(-std=c++17 -O2 -DNDEBUG -I/usr/include/eigen3)
g++ "${flags[@]}" -shared -fPIC -I"$pct" "$pct/a_star/a_star_search.cc" "$src/astar.cpp" -o astar.so
# Debug drawing is disabled. Omit the two unconditional visualization-only includes.
sed '/^#include <vizkit3d_debug_drawings/d' deps/dfki/src/TraversabilityGenerator3d.cpp > generator.cpp
flags+=(-fopenmp -frounding-math -Iinclude -Ideps/dfki/src -Ios/usr/include -Ios/usr/include/x86_64-linux-gnu -I/usr/include/pcl-1.14)
g++ "${flags[@]}" -c generator.cpp -o generator.o
g++ "${flags[@]}" -c "$src/dfki.cpp" -o dfki.o
g++ "${flags[@]}" -c deps/base-types/src/Angle.cpp deps/base-logging/src/logging/logging_printf_style.cpp deps/slam-maps/src/grid/TraversabilityMap3d.cpp
g++ -fopenmp -o dfki_map generator.o dfki.o Angle.o logging_printf_style.o TraversabilityMap3d.o \
    -Los/usr/lib/x86_64-linux-gnu -lpcl_segmentation -lpcl_sample_consensus -lpcl_filters \
    -lpcl_common -lboost_serialization -lmpfr -lgmp
