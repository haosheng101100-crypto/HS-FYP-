#!/usr/bin/env bash
# Reuse the verified native installation and require visible RViz.
set -euo pipefail
# A temporary hold avoids changing the user's persistent desktop power setting.
if [[ ${1:-fly} == fly && ${STAGE12_POWER_HOLD_ACTIVE:-0} != 1 ]]; then
  command -v powerprofilesctl >/dev/null
  export STAGE12_POWER_HOLD_ACTIVE=1
  exec powerprofilesctl launch --profile performance --reason 'Stage12 visible SITL real-time planning' bash "$0" "$@"
fi
if [[ ${1:-fly} == fly ]]; then
  [[ $(powerprofilesctl get) == performance ]] || { echo '性能模式未生效，停止。'; exit 2; }
  export STAGE12_POWER_PROFILE=performance
fi
python3 - <<'PY'
import os
from pathlib import Path
allowed=os.sched_getaffinity(0)
required={0,1,2,4,5,6,7,8,9,10,12,13,14,15,16,17,18,19}
if not required<=allowed: raise SystemExit('CPU可用范围变化，停止')
def core(i):
 p=Path(f'/sys/devices/system/cpu/cpu{i}/topology')
 return (p/'physical_package_id').read_text(),(p/'core_id').read_text()
if core(2)==core(10): raise SystemExit('规划器没有分到独立物理核，停止')
PY
export SIM_CORES=0-1 SENSOR_CORES=4-5 LIO_CORES=6-9
export PLANNER_CORES=2,10 BRIDGE_CORES=16 STAGE12_VIS_CORES=12-14
export TRUTH_CORES=15 AUX_CORES=17-19
# Keep only bounded exceptional scan evidence while the intermittent latency is investigated.
export STAGE12_SCAN_DIAGNOSTICS="${STAGE12_SCAN_DIAGNOSTICS:-1}"
export STAGE12_IMU_WORKER="${STAGE12_IMU_WORKER:-1}"
export STAGE12_SENSOR_PUBLICATION_MODE="${STAGE12_SENSOR_PUBLICATION_MODE:-ASYNCHRONOUS}"
export STAGE12_WORLD="${STAGE12_WORLD:-forest_hex20_dense.yaml}"
export STAGE12_SPEED="${STAGE12_SPEED:-4}"
export STAGE12_TAG="${STAGE12_TAG:-split-$(date +%Y%m%d-%H%M%S)}"
exec bash /home/sheng-hao/Documents/Codex/2026-12-22/new-chat/work/run_stage12_visual.sh "${1:-fly}"
