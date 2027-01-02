#!/usr/bin/env bash
set -eo pipefail
here=$(cd "$(dirname "$0")" && pwd)
export CFG=$(realpath "${GENERAL_M20_SOURCE_DIR:-$here/../general_m20_nav/upstream}/m20/config")
bash "$here/start.sh" bash -ec '
cd "$TMPDIR"
source install/setup.bash
export LD_LIBRARY_PATH="$CONDA_PREFIX/lib:${LD_LIBRARY_PATH:-}"
ros2 pkg executables scan_planner
for name in scan_planner_node closed_loop_controller; do
  bin="$(ros2 pkg prefix scan_planner)/lib/scan_planner/$name"
  if ldd "$bin" | grep "not found"; then exit 1; fi
  args=(--params-file "$CFG/controllers.yaml")
  if [[ "$name" == scan_planner_node ]]; then args=(--params-file "$CFG/planner.yaml" --params-file "$CFG/planner_m20.yaml"); fi
  timeout -s INT 4 "$bin" --ros-args "${args[@]}" > "$name.log" 2>&1 &
  pid=$!
  sleep 2
  kill -0 "$pid" || { tail "$name.log"; exit 1; }
  ros2 node list --no-daemon --spin-time 1
  wait "$pid" || test $? = 124
  tail -4 "$name.log"
done'
