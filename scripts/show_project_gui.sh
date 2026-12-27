#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname -- "$0")/.."

patch=/tmp/ogre-next-nv-patch/test-plugin/RenderSystem_GL3Plus.so
target=/usr/lib/x86_64-linux-gnu/OGRE-Next/RenderSystem_GL3Plus.so.2.2.5
check_patch() {
    [[ -r "$patch" &&
       "$(findmnt -n -T "$target" -o TARGET)" == "$target" &&
       "$(findmnt -n -T "$target" -o FSROOT)" == "$patch" &&
       "$(stat -Lc '%d:%i' "$patch")" == "$(stat -Lc '%d:%i' "$target")" ]]
}
ls -lh "$patch" || { echo "GL3Plus patch missing. GUI start stopped."; exit 2; }
findmnt -T "$target" -o TARGET,SOURCE,FSTYPE,FSROOT
if ! check_patch; then
    if [[ "$#" != 1 || "$1" != --bind-approved ]]; then
        echo "GL3Plus bind missing. Obtain explicit mount approval before starting the GUI."
        exit 3
    fi
    echo "Enter your Ubuntu password locally. Typed characters are hidden."
    sudo mount --bind /tmp/ogre-next-nv-patch/test-plugin/RenderSystem_GL3Plus.so /usr/lib/x86_64-linux-gnu/OGRE-Next/RenderSystem_GL3Plus.so.2.2.5
    findmnt -T "$target" -o TARGET,SOURCE,FSTYPE,FSROOT
fi
check_patch || { echo "GL3Plus source verification failed. GUI start stopped."; exit 4; }
source scripts/source_nav2.sh
run="$(mktemp -d "$PWD/results/warehouse_gui_$(date -u +%Y%m%dT%H%M%SZ)_XXXXXX")"
mkdir "$run/tmp"
export TMPDIR="$run/tmp" ROS_LOG_DIR="$run/ros" ROS_LOCALHOST_ONLY=1
export ROS_DOMAIN_ID="$((190 + RANDOM % 20))"
export IGN_PARTITION="$(basename "$run")" GZ_PARTITION="$(basename "$run")"
export IGN_HOMEDIR="$run" GZ_HOMEDIR="$run"
export OPENBLAS_NUM_THREADS=1 LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe
printf '%s\n' "$run"
findmnt -T "$target" -o TARGET,SOURCE,FSTYPE,FSROOT > "$run/gl3plus_mount.txt"
printf 'ROS_DOMAIN_ID=%s\nIGN_PARTITION=%s\n' "$ROS_DOMAIN_ID" "$IGN_PARTITION" > "$run/runtime.txt"

default_gui=/usr/share/ignition/ignition-gazebo6/gui/gui.config
if [[ -r "$default_gui" ]]; then
    python3 -B - "$default_gui" "$run/gui.config" <<'PY'
from pathlib import Path
import re, sys
source = Path(sys.argv[1]).read_text()
# Aim at warehouse centre (5, 4.5) from the south, with space for all four walls.
camera = "<camera_pose>5 -1 21.5 0 1.32035 1.570796</camera_pose>"
patched = re.sub(r"<camera_pose>[^<]*</camera_pose>", camera, source, count=1)
Path(sys.argv[2]).write_text(patched)
PY
fi

# Restore interrupt handling in the launch process even from a noninteractive terminal.
env --default-signal=INT ros2 launch ackermann_navigation navigation.launch.py "partition:=$IGN_PARTITION" \
    "sim_log_dir:=$run" warehouse:=true sensor_rendering:=x11 > "$run/navigation.log" 2>&1 &
ros_pid=$!
gui_pid=''
monitor_pid=''
cleanup() {
    if [[ -n "$monitor_pid" ]]; then
        kill -TERM "$monitor_pid" 2>/dev/null || true
    fi
    for id in "$gui_pid" "$ros_pid"; do
        if [[ -n "$id" ]] && kill -0 "$id" 2>/dev/null; then
            kill -INT "$id" 2>/dev/null || true
        fi
    done
    # Keep the terminal open until launch has finished reaping the server.
    wait "$ros_pid" 2>/dev/null || true
}
trap cleanup EXIT
trap 'exit 130' INT TERM
server_ready=0
for _ in $(seq 1 180); do
    if ! kill -0 "$ros_pid" 2>/dev/null; then
        echo "Sensor server stopped before readiness. See navigation.log in $run."
        exit 5
    fi
    if grep -Fq 'Managed nodes are active' "$run/navigation.log"; then
        server_ready=1
        break
    fi
    sleep .2
done
if [[ "$server_ready" != 1 ]]; then
    echo "LiDAR and navigation did not become ready. See navigation.log in $run."
    exit 6
fi
ls -lh "$patch"
findmnt -T "$target" -o TARGET,SOURCE,FSTYPE,FSROOT
check_patch || { echo "GL3Plus vanished before GUI start."; exit 4; }
if [[ -f "$run/gui.config" ]]; then
    ign gazebo -g -v 3 --gui-config "$run/gui.config" > "$run/gui.log" 2>&1 &
else
    ign gazebo -g -v 3 > "$run/gui.log" 2>&1 &
fi
gui_pid=$!
ready=0
for _ in $(seq 1 100); do
    if ! kill -0 "$gui_pid" 2>/dev/null || ! kill -0 "$ros_pid" 2>/dev/null; then
        echo "Gazebo or Nav2 exited during startup. See the logs in $run."
        exit 5
    fi
    if grep -Fq 'Loaded plugin [' "$run/gui.log" &&
       grep -Fq 'Managed nodes are active' "$run/navigation.log"; then
        ready=1
        break
    fi
    sleep .2
done
if [[ "$ready" != 1 ]]; then
    echo "GUI/Nav2 readiness was not established. See the logs in $run."
    exit 6
fi
python3 -B scripts/patrol_monitor.py > "$run/monitor.log" 2>&1 &
monitor_pid=$!
echo "Warehouse patrol starts in 8 seconds. Leave this terminal open."
sleep 8
kill -0 "$gui_pid" || { echo "Gazebo window closed before departure."; exit 5; }
python3 -B -u scripts/patrol.py "$run" --attach 2>&1 | tee "$run/demo_output.log" || {
    echo "Demo did not finish. The GUI and logs are kept open for inspection."
}
if [[ -s "$run/world.jsonl" && -s "$run/drive.csv" ]]; then
    python3 -B scripts/assess_warehouse.py "$run" || echo "Check the independent acceptance report."
    python3 -B scripts/export_patrol.py "$run" || echo "Replay not available."
fi
echo "Gazebo remains open. Close the GUI or press Ctrl+C to stop this demo instance."
wait "$gui_pid"

