#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname -- "$0")/.."
source scripts/source_nav2.sh
run="$(mktemp -d "$PWD/results/warehouse_run_XXXXXX")"
mkdir "$run/tmp"
export TMPDIR="$run/tmp" ROS_LOG_DIR="$run/ros" ROS_LOCALHOST_ONLY=1
export ROS_DOMAIN_ID="$((125 + RANDOM % 50))"
export IGN_PARTITION="$(basename "$run")" GZ_PARTITION="$(basename "$run")"
export IGN_HOMEDIR="$run" GZ_HOMEDIR="$run" OPENBLAS_NUM_THREADS=1
export LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe
printf '%s\n' "$run"
printf 'ROS_DOMAIN_ID=%s\nIGN_PARTITION=%s\n' "$ROS_DOMAIN_ID" "$IGN_PARTITION" > "$run/runtime.txt"
if [[ "$1" == "--check-control" ]]; then
    exec python3 -B -u scripts/check_patrol_control.py "$run"
fi
rc=0
python3 -B -u scripts/patrol.py "$run" 2>&1 | tee "$run/patrol.log" || rc=$?
if [[ -s "$run/drive.csv" && -s "$run/world.jsonl" ]]; then
    python3 -B scripts/assess_warehouse.py "$run" || rc=1
    python3 -B scripts/export_patrol.py "$run"
else
    exit 1
fi
exit "$rc"
