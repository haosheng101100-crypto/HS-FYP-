#!/bin/bash
set -eo pipefail
source "$(dirname "$(realpath "$0")")/env.sh"
source install/local_setup.bash
export AMENT_PREFIX_PATH="$ROOT/pc:$AMENT_PREFIX_PATH" LD_LIBRARY_PATH="$ROOT/pc/lib:$LD_LIBRARY_PATH"
export FASTRTPS_DEFAULT_PROFILES_FILE="$ROOT/local.xml" MPLBACKEND=Agg
unset ROS_LOCALHOST_ONLY ROS_AUTOMATIC_DISCOVERY_RANGE
export ROS_DOMAIN_ID=183
F="$ROOT/state/fixtures"
OUT=$(mktemp -d "$ROOT/state/hall-$(date +%Y%m%d-%H%M%S)-XXXX")
echo "$OUT"
export ROS_LOG_DIR="$OUT/ros"
python -u "$ROOT/hall.py" "$OUT" --with-bridge --pcd "$F/hall.pcd" --route "$F/hall.yaml" --output-json "$OUT/result.json" --output-png "$OUT/route.png" 2>&1 | tee "$OUT/run.log" | grep --line-buffered -v "getifaddrs: Operation not permitted"
