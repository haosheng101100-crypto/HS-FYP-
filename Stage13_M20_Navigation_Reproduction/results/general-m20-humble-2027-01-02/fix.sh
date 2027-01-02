#!/usr/bin/env bash
set -eo pipefail
here=$(cd "$(dirname "$0")" && pwd)
bash "$here/start.sh" bash -ec '
cd "$TMPDIR"
test -x tools/bin/patchelf || python -m pip install --no-cache-dir --target "$TMPDIR/tools" patchelf==0.17.2.4
while IFS= read -r -d "" f; do
  if [[ $(head -c4 "$f" | od -An -tx1 | tr -d " ") == 7f454c46 ]]; then
    tools/bin/patchelf --remove-rpath "$f"
  fi
done < <(find install -type f -path "*/lib/*" -print0)'
