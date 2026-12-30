#!/bin/bash
set -eo pipefail
BASE=$(dirname "$(realpath "$0")")
case "${1:-}" in
  --cases) shift; exec bash "$BASE/cases.sh" "$@" ;;
  --results|--replay)
    app=viewer.py
    if [[ $1 == --results ]]; then app=replay_checks.py; fi
    if [[ -n "${M20_ROS_PREFIX:-}" ]]; then
      export QT_PLUGIN_PATH="$M20_ROS_PREFIX/lib/qt6/plugins"
      exec "$M20_ROS_PREFIX/bin/python" "$BASE/$app" "$1"
    fi
    exec python3 "$BASE/$app" "$1"
    ;;
  --view)
    source "$BASE/env.sh"
    export QT_PLUGIN_PATH="$E/lib/qt6/plugins"
    exec python "$BASE/viewer.py" "$1"
    ;;
  --check)
    source "$BASE/env.sh"
    source install/local_setup.bash
    export AMENT_PREFIX_PATH="$ROOT/pc:$AMENT_PREFIX_PATH" LD_LIBRARY_PATH="$ROOT/pc/lib:$LD_LIBRARY_PATH"
    python "$BASE/verify.py"
    python - <<'PY'
from ament_index_python.packages import get_package_prefix
from scan_planner_msgs.msg import Bspline
from drdds.msg import NavCmd
import os,sys,subprocess,pathlib
root=pathlib.Path.cwd().parent
pkg=pathlib.Path(get_package_prefix('scan_planner'))
assert pkg==root/'pc'
for name in ('scan_planner_node','closed_loop_controller','twist_to_nav_cmd_bridge.py'):
 p=pkg/'lib/scan_planner'/name
 assert os.access(p,os.X_OK),p
 if p.suffix!='.py':
  out=subprocess.check_output(['ldd',p],text=True)
  if 'not found' in out:sys.exit(out)
for cfg in ('planner.yaml','planner_m20.yaml','controllers.yaml','nav_cmd_bridge.yaml'):
 assert (pkg/'share/scan_planner/config'/cfg).read_bytes()==(root/'m20/src/planner/plan_manage/config'/cfg).read_bytes()
sys.path.insert(0,str(root/'m20/src/planner/plan_manage/scripts'))
import sim_mode3_route as s
f=root/'state/fixtures'
w,frame=s.load_route_yaml(str(f/'hall.yaml'))
env=s.PcdEnvironment(str(f/'hall.pcd'),w,voxel_res=.1,clear_door_radius=0.)
assert len(w)==9 and abs(env.total_ref_len-8)<1e-5
print('M20 LiDAR Mode 3 PC environment ready. This check does not assess goal arrival.')
PY
    ;;
  '') exec bash "$BASE/hall.sh" ;;
  *) echo "Usage: bash run.sh [--check|--view|--replay|--cases|--results]" >&2; exit 2 ;;
esac
