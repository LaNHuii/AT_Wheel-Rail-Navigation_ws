#!/usr/bin/env bash
# Includes isolated in-process ROS tests with synthetic feedback. No hardware adapter.
set -eo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
export PATH=/usr/bin:/bin:/usr/sbin:/sbin
export OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1 PYTEST_DISABLE_PLUGIN_AUTOLOAD=1
unset PYTHONHOME PYTHONPATH CONDA_PREFIX AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH
export WR_NAV_ARTIFACT_ROOT="${WR_NAV_ARTIFACT_ROOT:-/tmp/wr_offline_$UID}"
mkdir -p log
run=$(mktemp -d "$PWD/log/offline_$(date +%Y%m%d_%H%M%S)_XXXX")
echo "Report directory $run"
python3 tools/offline_mission.py > "$run/mission.csv"
echo "Mission cases completed $(($(wc -l < "$run/mission.csv")-1))"
# Use the system compiler paired with Ubuntu libprotobuf ahead of ROS OR-Tools.
CMAKE_PROGRAM_PATH="/usr/bin${CMAKE_PROGRAM_PATH:+:$CMAKE_PROGRAM_PATH}" \
    ./tools/stage_build.sh --parallel-workers 2 --event-handlers desktop_notification- 2>&1 | tee "$run/build.log"
source /opt/ros/humble/setup.bash
source "$WR_NAV_ARTIFACT_ROOT/install/setup.bash"
export ROS_LOG_DIR="$run/ros"
mkdir -p "$ROS_LOG_DIR"
python3 -m pytest -q -p no:cacheprovider --import-mode=importlib src/*/test | tee "$run/pytest.txt"
for pkg in wr_chassis_gateway wr_loop_closure wr_swerve_controller wr_task_manager; do
    ctest --test-dir "$WR_NAV_ARTIFACT_ROOT/build/$pkg" --no-tests=error --output-on-failure
done | sed "s|$WR_NAV_ARTIFACT_ROOT|BUILD_ROOT|g" | tee "$run/ctest.txt"
ROS_LOCALHOST_ONLY=1 timeout 45 python3 tools/reverse_integration.py >"$run/reverse.log" 2>&1
grep "^CHECK " "$run/reverse.log"
python3 tools/test_return_audit.py
python3 tools/test_resilience.py
ROS_LOCALHOST_ONLY=1 timeout 15 python3 tools/rail_integration.py >"$run/rail.log" 2>&1
grep "^CHECK " "$run/rail.log"
for scenario in uncalibrated wrong_map calibrated; do
    ROS_LOCALHOST_ONLY=1 timeout 15 python3 tools/home_integration.py "$scenario" >"$run/$scenario.log" 2>&1
    grep "^CHECK " "$run/$scenario.log"
done
if [[ -n "${1:-}" ]]; then
    python3 tools/paired_field.py "$1" > "$run/paired.csv"
    echo "Matched field measurements $(($(wc -l < "$run/paired.csv")-1))"
    if [[ "${WR_GYRO_REPLAY:-0}" == 1 ]]; then
        python3 tools/test_gyro_replay.py 2>&1 | tee "$run/gyro_tests.txt"
        python3 tools/gyro_replay.py "$1" "$run/gyro_sample"
        python3 tools/gyro_replay.py "$1" "$run/gyro_full" --all-windows --codes E07 E10
    fi
fi
echo "All requested offline checks finished. No physical entry or Nav2 execution."
