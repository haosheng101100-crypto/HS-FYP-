#!/bin/bash
set -eo pipefail
source "$(dirname "$(realpath "$0")")/env.sh"
python "$ROOT/verify.py"
source install/local_setup.bash
export AMENT_PREFIX_PATH="$ROOT/pc:$AMENT_PREFIX_PATH" LD_LIBRARY_PATH="$ROOT/pc/lib:$LD_LIBRARY_PATH"
export FASTRTPS_DEFAULT_PROFILES_FILE="$ROOT/local.xml" MPLBACKEND=Agg
unset ROS_LOCALHOST_ONLY ROS_AUTOMATIC_DISCOVERY_RANGE
export ROS_DOMAIN_ID=183
OUT=$(mktemp -d "$ROOT/state/checks-$(date +%Y%m%d-%H%M%S)-XXXX")
echo "$OUT"
if [[ $# -eq 0 ]]; then set -- corner wall outage pole; fi
status=0
for name in "$@";do
 case "$name" in corner|wall|outage|pole|cleared|low|persistent|block_exit) ;; *) echo "unknown test: $name";exit 2;; esac
 mkdir "$OUT/$name"
 export ROS_LOG_DIR="$OUT/$name/ros"
 rc=0
 timeout -k 8s -s INT 60s python -u "$ROOT/checks.py" "$name" "$OUT/$name" >"$OUT/$name/run.log" 2>&1 || rc=$?
 echo "$rc" > "$OUT/$name/exit-code"
 echo "$name rc=$rc"
 tail -4 "$OUT/$name/run.log" |cut -c1-450
 if [[ "$rc" != 0 ]]; then status=1; fi
done
exit "$status"
