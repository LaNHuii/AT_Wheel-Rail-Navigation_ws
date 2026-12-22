#!/usr/bin/env bash
# 阶段 B 完整任务链验收：使用产品行为树与 RuntimeRailTransition，
# 连续验证跟随、进轨、轨内运动、离轨和遥控接管。
set -o pipefail

WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
ART=/tmp/at_wheel_rail_navigation
OUT=/tmp/stage_b_acceptance
LOG="$OUT/full_pipeline.log"
mkdir -p "$OUT"

# ROS 2 必须使用系统 Python；Conda 的 libstdc++ 会导致 rclpy 导入失败。
export PATH="/usr/bin:/bin:/usr/sbin:/sbin"
unset PYTHONHOME PYTHONPATH CONDA_PREFIX CONDA_DEFAULT_ENV
export ROS_LOG_DIR=/tmp/wr_stage_b_ros_log
mkdir -p "$ROS_LOG_DIR"
source /opt/ros/humble/setup.bash
source /usr/share/gazebo/setup.bash 2>/dev/null || true

cd "$WS" || exit 1
./tools/stage_build.sh || exit 1
source "$ART/install/setup.bash"

# 清理前一轮异常中断留下的仿真进程，保证 Gazebo master 端口可用。
pkill -f "[r]os2 launch" 2>/dev/null || true
pkill -f gzserver 2>/dev/null || true
pkill -f gzclient 2>/dev/null || true
sleep 2

timeout 150 ros2 launch wr_gazebo demo_full_pipeline.launch.py \
  gui:=false auto_run:=true 2>&1 | tee "$LOG"
status=${PIPESTATUS[0]}

if grep -q "ALL PERSON-FOLLOW WORKFLOW CHECKS PASSED" "$LOG"; then
  echo "STAGE_B_FULL_PIPELINE_ACCEPTANCE_PASSED"
  exit 0
fi

echo "STAGE_B_FULL_PIPELINE_ACCEPTANCE_FAILED (launch status=$status)"
grep -E "FAIL:|Traceback|process has died" "$LOG" | tail -30
exit 1
