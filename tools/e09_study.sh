#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
export PATH=/usr/bin:/bin:/usr/sbin:/sbin OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
unset PYTHONHOME PYTHONPATH CONDA_PREFIX AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH
source /opt/ros/humble/setup.bash
bags=${1:?supply MID360S bags directory}
mkdir -p log
out=$(mktemp -d "$PWD/log/e09_XXXXXXXX")
echo "$out"
tools/build_field_registration.sh
python3 tools/test_e09_motion.py
python3 tools/e09_motion.py "$bags" "$out/motion.csv"
python3 tools/cross_session.py "$bags" "$out/poses.csv" --full-pose
python3 tools/e09_audit.py "$bags" "$out"
python3 tools/e09_segments.py "$out"
MPLCONFIGDIR="$out/mpl" python3 tools/plot_e09_audit.py "$out"
cut -d, -f1,2 "$out/audit.csv"
