#!/usr/bin/env bash
# Offline only. E05 + E09 recordings are read in immutable mode.
set -eo pipefail
cd "$(dirname "$0")/.."
export PATH=/usr/bin:/bin OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
unset PYTHONHOME PYTHONPATH CONDA_PREFIX AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH
source /opt/ros/humble/setup.bash
bags=${1:?pass the directory containing E05 and E09}
mkdir -p log
out=$(mktemp -d "$PWD/log/complete_XXXXXXXX")
echo "$out"
mkdir "$out/wide"
export MPLCONFIGDIR="$out/mpl"
tools/build_grid.sh
tools/build_controller.sh
tools/build_amcl.sh
python3 tools/e05_visibility.py "$bags" docs/evidence/e05_plan_20261222/dense.npz "$out/temporal.npz"
ln -s temporal.npz "$out/views.npz"
python3 tools/return_route.py "$out"
RATES='2 1 100' tools/replay_controllers.sh "$out"
python3 tools/check_controllers.py "$out"
python3 tools/rectangle_route.py "$out"
python3 tools/fixed_heading.py "$out" --baseline
python3 tools/fixed_heading.py "$out" --fast
python3 tools/fixed_heading.py "$out"
python3 tools/e09_laser.py "$bags" "$out/laser.npz"
python3 tools/amcl_check.py "$out" --sweep | tee "$out/amcl.log"
python3 tools/e09_planes.py "$bags" "$out/wide/planes.csv" | tee "$out/wide/sequence.log"
python3 tools/return_evidence.py "$out"
cat "$out/status.json"
