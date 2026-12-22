#!/usr/bin/env bash
set -eo pipefail
ulimit -c 0
cd "$(dirname "$0")/.."
source /opt/ros/humble/setup.bash
out=${1:?output directory}
export ROS_HOME="$out/ros" ROS_LOG_DIR="$out/ros/log" ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=187
mkdir -p "$ROS_LOG_DIR"
run_controller(){
  name="$1_$2_$3"
  timeout 240 log/controller_replay "$1" "$out/$2.bin" "$out/$name.csv" 13500 "$3" \
    --ros-args --params-file src/wr_global_navigation/config/nav2_return.yaml \
    --params-file tools/replay_map.yaml >"$out/$name.log" 2>&1
}
failed=0
for rate in ${RATES:-2 1 100}; do
  pids=()
  for controller in FollowPath DWB; do
    for planner in Smac2D NavFn; do
      run_controller "$controller" "$planner" "$rate" &
      pids+=("$!")
    done
  done
  for pid in "${pids[@]}"; do wait "$pid" || failed=1; done
done
exit "$failed"
