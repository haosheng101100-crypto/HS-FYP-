#!/usr/bin/env bash
# Usage: bash start.sh [command ...]  (default: isolated interactive shell)
set -eo pipefail
here=$(cd "$(dirname "$0")" && pwd)
M=${MICROMAMBA_EXE:-"$HOME/Documents/Codex/2026-12-22/new-chat/work/stage12-data/super_super_apm/.build/tools/micromamba"}
if [[ ! -x "$M" ]]; then M=$(command -v micromamba); fi
D=$(cat "$here/current" 2>/dev/null || true)
if [[ ! "$D" == /dev/shm/m20.?????? || ! -O "$D" || ! -d "$D" || -L "$D" ]]; then
  D=$(mktemp -d /dev/shm/m20.XXXXXX)
  echo "$D" > "$here/current"
fi
export TMPDIR="$D" MAMBA_ROOT_PREFIX="$D/mm" XDG_CACHE_HOME="$D/cache" ROS_LOG_DIR="$D/log"
export MAMBA_USE_SHARDED_REPODATA=false MAMBA_DOWNLOAD_THREADS=10
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=87
if [[ ! -f "$D/verified" ]]; then
  if [[ ! -x "$D/ros/bin/ros2" ]]; then
    "$M" create -y --no-rc -p "$D/ros" -f "$here/humble.lock"
  fi
  "$M" run -p "$D/ros" python "$here/smoke.py"
  touch "$D/verified"
fi
if [[ $# == 0 ]]; then set -- bash --norc -i; fi
exec "$M" run -p "$D/ros" "$@"
