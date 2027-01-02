#!/usr/bin/env bash
set -eo pipefail
here=$(cd "$(dirname "$0")" && pwd)
if [[ $# == 0 ]]; then set -- bash --norc -i; fi
bash "$here/start.sh" bash -ec '
source "$TMPDIR/install/setup.bash"
export LD_LIBRARY_PATH="$CONDA_PREFIX/lib:${LD_LIBRARY_PATH:-}"
exec "$@"' _ "$@"
