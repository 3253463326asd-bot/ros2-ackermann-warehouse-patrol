#!/usr/bin/env bash
# Restore a viewer on a completed, still-running simulation. Never start another vehicle.
set -eo pipefail
cd "$(dirname -- "$0")/.."
[[ "$1" =~ ^warehouse_gui_[0-9]+T[0-9]+Z_[A-Za-z0-9]+$ && "$2" =~ ^[0-9]+$ ]] || exit 2
run="$PWD/results/$1"
server=$2
grep -aFq "$run/sensor_world.sdf" "/proc/$server/cmdline" || exit 3
grep -Fq '"mode": "DOCKED"' "$run/events.jsonl" || exit 4
export IGN_PARTITION="$1" GZ_PARTITION="$1" IGN_HOMEDIR="$run" GZ_HOMEDIR="$run"
export TMPDIR="$run/tmp" LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe
log=$(mktemp "$run/viewer_XXXXXX")
patch=/tmp/ogre-next-nv-patch/test-plugin/RenderSystem_GL3Plus.so
target=/usr/lib/x86_64-linux-gnu/OGRE-Next/RenderSystem_GL3Plus.so.2.2.5
ls -lh "$patch" | tee -a "$log"
findmnt -T "$target" -o TARGET,SOURCE,FSTYPE,FSROOT | tee -a "$log"
[[ "$(findmnt -n -T "$target" -o TARGET)" == "$target" &&
   "$(findmnt -n -T "$target" -o FSROOT)" == "$patch" &&
   "$(stat -Lc '%d:%i' "$patch")" == "$(stat -Lc '%d:%i' "$target")" ]] || exit 5
ign gazebo -g -v 3 --gui-config "$run/gui.config" >> "$log" 2>&1
if grep -aFq "$run/sensor_world.sdf" "/proc/$server/cmdline"; then
    kill -INT "$server"
fi
