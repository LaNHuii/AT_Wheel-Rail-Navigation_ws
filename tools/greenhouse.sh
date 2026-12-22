#!/usr/bin/env bash
# 保持 GUI，按 Ctrl-C 退出。不终止其他 ROS/Gazebo 进程。
set -eo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
export PATH=/usr/bin:/bin:/usr/sbin:/sbin
unset PYTHONHOME PYTHONPATH CONDA_PREFIX CONDA_DEFAULT_ENV AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH LD_LIBRARY_PATH
export ROS_DOMAIN_ID="${WR_DOMAIN:-142}" GAZEBO_MASTER_URI="http://127.0.0.1:${WR_PORT:-11442}"
export WR_NAV_ARTIFACT_ROOT="${WR_NAV_ARTIFACT_ROOT:-/tmp/wr_greenhouse_$UID}"
export OPENBLAS_NUM_THREADS=1
export GAZEBO_RESOURCE_PATH="/usr/share/gazebo-11${GAZEBO_RESOURCE_PATH:+:$GAZEBO_RESOURCE_PATH}"
mkdir -p "$PWD/log"
build_log="$PWD/log/greenhouse_build_$$.txt"
./tools/stage_build.sh --parallel-workers 2 --event-handlers desktop_notification- 2>&1 | tee "$build_log"
source /opt/ros/humble/setup.bash
source "$WR_NAV_ARTIFACT_ROOT/install/setup.bash"

launch_greenhouse_case() {
    run_dir="$PWD/log/greenhouse_$(date +%Y%m%d_%H%M%S)"
    mkdir "$run_dir"
    export ROS_LOG_DIR="$run_dir/ros"
    mkdir "$ROS_LOG_DIR"
    cp "$build_log" "$run_dir/build.log"
    printf '%s\n' "$@" > "$run_dir/launch_args.txt"
    printf 'Gazebo %s\n' "$*"
    ros2 launch wr_gazebo greenhouse.launch.py "$@" 2>&1 | tee "$run_dir/launch.log"
}

if [[ "${1:-}" == "--sweep" ]]; then
    trap 'exit 130' INT TERM
    for offset in 0.026 0.025 0.027; do
        launch_greenhouse_case bench:=true batch:=true module_y_offset:="$offset"
        if grep -q 'static bench completed' "$run_dir/launch.log"; then
            python3 tools/audit_static.py "$ROS_LOG_DIR/greenhouse_bench.csv"
            exit 0
        fi
        grep -q 'BATCH_TIMEOUT_RELEASED' "$run_dir/launch.log" || exit 1
    done
    printf 'No complete static trial. See logs.\n'
    exit 1
else
    launch_greenhouse_case "$@"
fi
