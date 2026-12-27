#!/usr/bin/env bash
set -euo pipefail

patch=/tmp/ogre-next-nv-patch/test-plugin/RenderSystem_GL3Plus.so
target=/usr/lib/x86_64-linux-gnu/OGRE-Next/RenderSystem_GL3Plus.so.2.2.5

# Every GUI start checks both the mount source and the mounted file.
ls -lh "$patch" || { echo "GL3Plus patch missing. Gazebo GUI was stopped."; exit 2; }
findmnt -T "$target" -o TARGET,SOURCE,FSTYPE,FSROOT

patch_is_bound() {
    [[ "$(findmnt -n -T "$target" -o TARGET)" == "$target" &&
       "$(findmnt -n -T "$target" -o FSROOT)" == "$patch" &&
       "$(stat -Lc '%d:%i' "$patch")" == "$(stat -Lc '%d:%i' "$target")" ]]
}

if ! patch_is_bound; then
    if [[ "$#" -ne 1 || "$1" != --bind-approved ]]; then
        echo "The required GL3Plus mount is missing. Obtain approval before the sudo bind mount."
        exit 3
    fi
    echo "Enter your Ubuntu password at the sudo prompt. Typed characters are hidden."
    sudo mount --bind /tmp/ogre-next-nv-patch/test-plugin/RenderSystem_GL3Plus.so /usr/lib/x86_64-linux-gnu/OGRE-Next/RenderSystem_GL3Plus.so.2.2.5
    findmnt -T "$target" -o TARGET,SOURCE,FSTYPE,FSROOT
fi
patch_is_bound || { echo "GL3Plus bind could not be verified. Gazebo GUI was stopped."; exit 4; }

cd "$(dirname -- "$0")/.."
world="$PWD/src/ackermann_description/worlds/flat_test.sdf"
run="$(mktemp -d "$PWD/results/stage1_gui_$(date -u +%Y%m%dT%H%M%SZ)_XXXXXX")"
export IGN_PARTITION="$(basename "$run")"
export GZ_PARTITION="$IGN_PARTITION"
export IGN_HOMEDIR="$run"
export GZ_HOMEDIR="$run"
export SDF_PATH="$PWD/src/ackermann_description/models"
export IGN_GAZEBO_RESOURCE_PATH="$SDF_PATH"
printf 'GL3Plus patch bind verified. Launching the project world.\n%s\n' "$run"
findmnt -T "$target" -o TARGET,SOURCE,FSTYPE,FSROOT > "$run/gl3plus_mount.txt"
ign gazebo -v 4 --physics-engine ignition-physics-dartsim-plugin "$world" 2>&1 | tee "$run/gazebo.log"
