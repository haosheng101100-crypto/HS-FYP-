#!/bin/bash
set -eo pipefail
source "$(dirname "$0")/env.sh"
colcon build --symlink-install --parallel-workers 2 --cmake-force-configure --continue-on-error --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON -DRMW_IMPLEMENTATION=rmw_fastrtps_cpp -DCMAKE_PROJECT_INCLUDE="$ROOT/compat/lto.cmake" 2>&1 | tee "$ROOT/state/build.log"
