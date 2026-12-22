#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
export PATH=/usr/bin:/bin OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
unset PYTHONHOME PYTHONPATH CONDA_PREFIX AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH
source /opt/ros/humble/setup.bash
bags=${1:?supply MID360S bags directory}
mkdir -p log
out=$(mktemp -d "$PWD/log/e05_XXXXXXXX")
echo "$out"
tools/build_grid.sh
python3 tools/test_e05_plan.py 2>&1 | tee "$out/tests.txt"
python3 tools/e05_dense.py "$bags" "$out/dense.npz" | tee "$out/dense.log"
python3 tools/e05_plan.py "$out" | tee "$out/map.log"
MPLCONFIGDIR="$out/mpl" python3 tools/plot_e05_plan.py "$out"
