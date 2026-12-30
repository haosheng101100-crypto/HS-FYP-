#!/bin/bash
set -eo pipefail
source "$(dirname "$(realpath "$0")")/env.sh"
python "$ROOT/verify.py"
python "$ROOT/deps.py"
python "$ROOT/verify.py" --fetch
source "$ROOT/env.sh"
python -c 'import cv_bridge, cv2, rclpy, matplotlib, numpy'
bash "$ROOT/build.sh"
source install/local_setup.bash
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python -m pytest -q -p no:cacheprovider --tb=short scripts/test_m20_cpu.py scripts/test_m20_mapping.py src/planner/plan_manage/test/test_{m20_pipeline,reference_path_publisher}_unit.py 2>&1 | tee "$ROOT/state/tests.log"
colcon test --packages-select scan_planner super_lio --return-code-on-test-failure
colcon test-result --verbose
F=$ROOT/state/fixtures
python src/planner/plan_manage/scripts/sim_mode3_route.py --with-bridge --pcd "$F/hall.pcd" --route "$F/hall.yaml" --output-json "$ROOT/state/hall.json" --output-png "$ROOT/state/hall.png"
