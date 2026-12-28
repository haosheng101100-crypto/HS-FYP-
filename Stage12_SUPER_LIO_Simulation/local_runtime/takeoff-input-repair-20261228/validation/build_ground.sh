#!/usr/bin/env bash
# Reuse the existing checkout; transient compiler output stays in RAM.
set -euo pipefail
root=/home/sheng-hao/Documents/Codex/2026-12-22/new-chat/work/stage12-data/super_super_apm
ap="$root/.build/ardupilot"
out=/tmp/stage12-ground-build
patches=("$root/sim/legacy/apm-0001-sitl-truth-tap.patch"
         "$root/sim/patches/ardupilot-guided-tilt-lead.patch"
         "$root/sim/patches/ardupilot-ground-contact.patch")
cd "$ap"
git diff --quiet
git diff --cached --quiet
applied=()
restore() {
  for ((i=${#applied[@]}-1;i>=0;--i)); do git apply -R "${applied[i]}"; done
}
trap restore EXIT
for patch in "${patches[@]}"; do git apply "$patch";applied+=("$patch");done
./waf configure --board sitl --out "$out"
./waf copter -j 4
destination="$ap/build/sitl/bin/arducopter.tap-patched"
install -m 755 "$out/sitl/bin/arducopter" "$destination.new"
mv -f -- "$destination.new" "$destination"
{ printf '%s\n' "$(git rev-parse HEAD)";cat "${patches[@]}"; } | sha256sum | cut -d ' ' -f 1 > "$destination.sha256"
sha256sum "$destination"
