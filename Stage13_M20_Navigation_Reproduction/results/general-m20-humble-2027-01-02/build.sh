#!/usr/bin/env bash
set -eo pipefail
here=$(cd "$(dirname "$0")" && pwd)
U=${GENERAL_M20_SOURCE_DIR:-"$here/../general_m20_nav/upstream"}
U=$(realpath "$U")
B=${M20_TOOLCHAIN:-"$HOME/Documents/Codex/2026-12-22/new-chat/work/stage12-data/super_super_apm/.build/native-env"}
if [[ -x "$B/bin/g++" ]]; then
  export PATH="$PATH:$B/bin" CC="$B/bin/gcc" CXX="$B/bin/g++"
fi
export CMAKE_BUILD_PARALLEL_LEVEL=2
exec bash "$here/start.sh" bash -ec '
cd "$TMPDIR"
export CMAKE_PREFIX_PATH="$CONDA_PREFIX:${CMAKE_PREFIX_PATH:-}"
colcon build --base-paths "$1/m20" "$1/scan_planner" --executor sequential --continue-on-error --cmake-args -DBUILD_TESTING=OFF -DCMAKE_POLICY_VERSION_MINIMUM=3.5
' _ "$U"
