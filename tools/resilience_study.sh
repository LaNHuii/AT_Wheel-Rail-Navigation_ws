#!/usr/bin/env bash
# Read-only bag replay. Results always go into a new directory.
set -eo pipefail
bags=$(realpath "${1:?supply field bags directory}")
cd "$(dirname "$0")/.."
export PATH=/usr/bin:/bin OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
unset PYTHONHOME PYTHONPATH CONDA_PREFIX AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH
source /opt/ros/humble/setup.bash
mkdir -p log
out=$(mktemp -d "$PWD/log/resilience_XXXXXXXX")
echo "$out"
export MPLCONFIGDIR="$out/mpl"
for code in E01 E02 E03 E04 E05 E07 E08 E09 E10; do
  python3 tools/field_quality.py "$bags"/"$code"_* > "$out/$code.json"
done
python3 tools/paired_field.py "$bags" > "$out/pairs.csv"
python3 tools/confirm_rails.py "$bags" > "$out/confirm.csv"
python3 tools/confirm_rails.py "$bags" E04 E10 --lateral 0 > "$out/center_prior.csv"
python3 tools/ambiguity_review.py "$out"
python3 tools/replan_audit.py "$out"
python3 tools/plot_resilience.py "$out"
echo "OFFLINE ONLY $out"
