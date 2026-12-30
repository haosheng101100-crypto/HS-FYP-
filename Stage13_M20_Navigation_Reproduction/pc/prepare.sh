#!/bin/bash
# Materialize a clean, independent PC workspace from the locked gitlink.
set -eo pipefail
cd "$(dirname "$(realpath "$0")")"
python3 ../check_source.py
mkdir -p m20 state
source ./env.sh
python - <<'PY'
import pathlib,hashlib,shutil,json,os,sys
base=pathlib.Path(os.environ['ROOT'])
src=base.parent/'upstream'/'ros2_m20pro_deploy'
manifest=json.loads((base/'files.json').read_text())
for name,sha in manifest.items():
    if name.endswith(('.mesh','.dae','.png')):
        continue
    source=src/name
    dst=base/'m20'/name
    if not dst.exists():
        dst.parent.mkdir(parents=True,exist_ok=True)
        shutil.copy2(source,dst)
    data=dst.read_bytes()
    if hashlib.sha1(b'blob %d\0'%len(data)+data).hexdigest()!=sha:
        sys.exit('Source mismatch: '+name)
sys.path.insert(0,str(base/'m20/src/planner/plan_manage/test'))
from benchmark_m20_routes import write_fixtures
write_fixtures(base/'state/fixtures')
PY
python "$ROOT/verify.py"
colcon build --packages-select drdds scan_planner_msgs --executor sequential --cmake-args -DCMAKE_BUILD_TYPE=Release
bash "$ROOT/lidar-build.sh"
bash "$ROOT/run.sh" --check
