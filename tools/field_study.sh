#!/usr/bin/env bash
# Read-only E-series replay. Creates a new log directory on each run.
set -eo pipefail
cd "$(dirname "$0")/.."
export PATH=/usr/bin:/bin:/usr/sbin:/sbin OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
unset PYTHONHOME PYTHONPATH CONDA_PREFIX AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH
source /opt/ros/humble/setup.bash
bags=${1:?supply MID360S bags directory}
mkdir -p log
out=$(mktemp -d "$PWD/log/field_XXXXXXXX")
echo "$out"
export MPLCONFIGDIR="$out/mpl"
exec >"$out/run.log" 2>&1
tools/build_field_registration.sh
python3 tools/test_field_methods.py
python3 tools/test_gyro_replay.py
batch() {
    local p fail=0
    for p in "$@"; do wait "$p" || fail=1; done
    return "$fail"
}
python3 tools/cross_session.py "$bags" "$out/combined.csv" & combined=$!
python3 tools/cross_session.py "$bags" "$out/polar_only.csv" --polar-only & baseline=$!
python3 tools/adaptive_rail.py "$bags" "$out/static.csv" --codes E01 E02 E03 E04
batch "$combined" "$baseline"
runs=()
for b in E07 E08 E10; do
    python3 tools/adaptive_rail.py "$bags" "$out/$b.csv" --codes "$b" --samples 0 &
    runs+=("$!")
done
batch "${runs[@]}"
python3 tools/field_summary.py "$out" "$bags/../maps/E05_fastlio_initial"
echo "complete"
