#!/usr/bin/env bash
set -euo pipefail

if [[ ${1:-} == --help ]]; then
    printf '%s\n' 'Usage: PX4_DIR="$HOME/PX4-Autopilot" DRONES=2 bash launch_px4_sitl.sh'
    exit 0
fi

drones=${DRONES:-2}
if (( $# != 0 )) || [[ ! $drones =~ ^([1-9]|10)$ ]]; then
    printf '%s\n' 'Set DRONES to an integer from 1 to 10. See --help.' >&2
    exit 2
fi
if [[ $(uname -s) != Linux ]]; then
    printf '%s\n' 'Run this launcher in Ubuntu or WSL2.' >&2
    exit 2
fi
for command in gz setsid; do
    if ! command -v "$command" >/dev/null; then
        printf 'Missing executable: %s\n' "$command" >&2
        exit 2
    fi
done

px4_dir=${PX4_DIR:-"$HOME/PX4-Autopilot"}
if [[ ! -d $px4_dir ]]; then
    printf 'PX4 checkout not found: %s\n' "$px4_dir" >&2
    exit 2
fi
px4_dir=$(cd -- "$px4_dir" && pwd -P)
build="$px4_dir/build/px4_sitl_default"
px4="$build/bin/px4"
world="$px4_dir/Tools/simulation/gz/worlds/default.sdf"
if [[ ! -x $px4 || ! -d $build/etc || ! -r $build/rootfs/gz_env.sh || ! -r $world ]]; then
    printf 'PX4 SITL or its Gazebo assets are missing from %s. See SITL_SETUP.md.\n' "$px4_dir" >&2
    exit 2
fi

run_dir=$(mktemp -d "${TMPDIR:-/tmp}/swarmos-px4.XXXXXXXX")
export HEADLESS=1 GZ_IP=127.0.0.1 GZ_PARTITION="${run_dir##*/}"
export GZ_SIM_RESOURCE_PATH="${GZ_SIM_RESOURCE_PATH:-}"
export GZ_SIM_SYSTEM_PLUGIN_PATH="${GZ_SIM_SYSTEM_PLUGIN_PATH:-}"
# The generated PX4 script provides the pinned model, world, and plugin paths.
source "$build/rootfs/gz_env.sh"

pids=()
cleanup() {
    for pid in "${pids[@]}"; do
        kill -TERM -- "-$pid" 2>/dev/null || true
    done
    for pid in "${pids[@]}"; do
        wait "$pid" 2>/dev/null || true
    done
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

setsid gz sim -s -r "$world" >"$run_dir/gazebo.log" 2>&1 &
pids+=("$!")
printf 'Gazebo and PX4 logs: %s\n' "$run_dir"

for ((index = 0; index < drones; index++)); do
    work_dir="$run_dir/instance-$index"
    mkdir -- "$work_dir"
    east=$(( (index % 3) * 30 ))
    north=$(( (index / 3) * 30 ))
    PX4_GZ_STANDALONE=1 PX4_GZ_WORLD=default PX4_SIM_MODEL=gz_x500 PX4_SYS_AUTOSTART=4001 \
        PX4_GZ_MODEL_POSE="$east,$north" \
        setsid "$px4" -d -i "$index" -w "$work_dir" "$build/etc" >"$work_dir/px4.log" 2>&1 &
    pids+=("$!")
    printf 'Starting drone %d, MAVLink system %d, telemetry on UDP 127.0.0.1:%d\n' \
        "$index" "$((index + 1))" "$((14540 + index))"
done

status=0
wait -n "${pids[@]}" || status=$?
printf 'A simulator process exited (status %d). See %s for logs.\n' "$status" "$run_dir" >&2
if (( status == 0 )); then
    exit 1
fi
exit "$status"
