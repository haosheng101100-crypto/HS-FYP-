#!/bin/bash
set -eo pipefail
source "$(dirname "$(realpath "$0")")/env.sh"
source install/local_setup.bash
cd ../lidar
export P="$ROOT/pc"
export CMAKE_PREFIX_PATH="$P:$CMAKE_PREFIX_PATH" AMENT_PREFIX_PATH="$P:$AMENT_PREFIX_PATH"
mkdir -p "$P"
BUILDDIR=$(mktemp -d /tmp/m20pc.XXXXXX)
trap 'rm -rf -- "$BUILDDIR"' EXIT
for pkg in plan_env path_searching bspline_opt traj_utils plan_manage; do
 echo "Building $pkg"
 b="$BUILDDIR/$pkg"
 cmake -S src/$pkg -B "$b" -DCMAKE_INSTALL_PREFIX="$P" -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON -DCMAKE_CXX_FLAGS_RELEASE="-O2 -DNDEBUG"
 if [[ $pkg == plan_manage ]]; then
  cmake --build "$b" --parallel 3 --target scan_planner_node closed_loop_controller
  mkdir -p "$P/lib/scan_planner" "$P/share/scan_planner" "$P/share/ament_index/resource_index/packages"
  cp "$b"/{scan_planner_node,closed_loop_controller} "$P/lib/scan_planner/"
  cp -r src/plan_manage/config "$P/share/scan_planner/"
  cp src/plan_manage/scripts/*.py "$P/lib/scan_planner/"
  touch "$P/share/ament_index/resource_index/packages/scan_planner"
 else
  cmake --build "$b" --parallel 3 --target "$pkg"
  cmake --install "$b"
 fi
done
