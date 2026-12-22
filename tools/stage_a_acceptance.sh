#!/usr/bin/env bash
# 阶段 A 完整验收：一次性跑完正常夹轨、故障退出、分阶段路径、回归与单元测试。
# 用法：tools/stage_a_acceptance.sh
# 输出：每步 PASS/FAIL 汇总 + 详细证据（同时写 /tmp/stage_a_acceptance/）
set -o pipefail

WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
ART=/tmp/at_wheel_rail_navigation
OUT=/tmp/stage_a_acceptance
mkdir -p "$OUT"
export PATH="/usr/bin:/bin:${PATH}"
unset PYTHONHOME PYTHONPATH
export ROS_LOG_DIR=/tmp/dsh_ros_log
mkdir -p "$ROS_LOG_DIR"
source /opt/ros/humble/setup.bash
source /usr/share/gazebo/setup.bash 2>/dev/null || true
cd "$WS" || exit 1

RESULTS=()
record() { RESULTS+=("$1"); }

stop_all() {
  pkill -f "[r]os2 launch" 2>/dev/null
  sleep 2
  pkill -f gzserver 2>/dev/null
  pkill -f gzclient 2>/dev/null
  pkill -f "[r]os2 run" 2>/dev/null
  pkill -f rail_controller_node 2>/dev/null
  pkill -f simulated_rail_constraint 2>/dev/null
  sleep 2
  pkill -9 -f gzserver 2>/dev/null
  for _ in $(seq 1 20); do
    ss -tln 2>/dev/null | grep -q 11345 || return 0
    sleep 1
  done
}

echo "########## 构建 ##########"
./tools/stage_build.sh 2>&1 | tail -3
source "${ART}/install/setup.bash"

echo "########## 1/6 正常夹轨可见性 ##########"
stop_all
L1="$OUT/1_normal.log"
timeout 180 ros2 launch wr_gazebo physical_rail_clamp.launch.py \
  gui:=false auto_verify:=true uncontactable:=-1 > "$L1" 2>&1 &
for _ in $(seq 1 150); do
  grep -qE "STAGED_CLAMP_VISIBILITY_VERIFICATION_PASSED|^FAIL:" "$L1" && break
  sleep 1
done
grep -E "STAGED_CLAMP|^FAIL:|INFO: 探测角|INFO: 选中|INFO: 夹轨状态|INFO: 上轨状态" "$L1" | head -12
grep -q "STAGED_CLAMP_VISIBILITY_VERIFICATION_PASSED" "$L1" \
  && record "1 正常夹轨可见性: PASS" || record "1 正常夹轨可见性: FAIL"
stop_all

echo "########## 2/6 单轮故障退出 ##########"
L2="$OUT/2_failure.log"
timeout 180 ros2 launch wr_gazebo physical_rail_clamp.launch.py \
  gui:=false auto_verify:=true uncontactable:=3 > "$L2" 2>&1 &
for _ in $(seq 1 150); do
  grep -qE "STAGED_CLAMP_FAILURE_EXIT_VERIFICATION_PASSED|^FAIL:" "$L2" && break
  sleep 1
done
grep -E "STAGED_CLAMP|^FAIL:|TIMEOUT|OBSTRUCTED|INFO: 上轨状态" "$L2" | head -12
grep -q "STAGED_CLAMP_FAILURE_EXIT_VERIFICATION_PASSED" "$L2" \
  && record "2 单轮故障退出: PASS" || record "2 单轮故障退出: FAIL"
stop_all

echo "########## 3/6 分阶段路径阶段可观测性 ##########"
L3="$OUT/3_staged.log"
V3="$OUT/3_staged_verifier.log"
timeout 200 ros2 run wr_gazebo verify_staged_clamp_visibility.py --ros-args \
  -p timeout:=150.0 > "$V3" 2>&1 &
sleep 3
timeout 200 ros2 launch wr_gazebo demo_rail_transition.launch.py \
  gui:=false auto_run:=true > "$L3" 2>&1 &
for _ in $(seq 1 180); do
  grep -qE "STAGED_CLAMP_VISIBILITY_VERIFICATION_PASSED|^FAIL:" "$V3" && break
  sleep 1
done
tail -20 "$V3"
echo "---- 状态面板观测到的上轨阶段 ----"
grep -oE "上轨=[^ |]+" "$L3" | sort | uniq -c | sort -rn
grep -q "STAGED_CLAMP_VISIBILITY_VERIFICATION_PASSED" "$V3" \
  && record "3 分阶段阶段可观测性: PASS" || record "3 分阶段阶段可观测性: FAIL"
stop_all

echo "########## 4/6 夹轨状态 + 轨道运动回归 ##########"
L4="$OUT/4_clamp_motion.log"
timeout 180 ros2 launch wr_gazebo physical_rail_clamp.launch.py gui:=false > "$L4" 2>&1 &
for _ in $(seq 1 45); do
  grep -q "Four steering modules confirmed rail contact" "$L4" && break
  sleep 1
done
timeout 60 ros2 run wr_gazebo verify_rail_clamp.py --ros-args \
  -p allow_straightened_contact:=true > "$OUT/4_clamp.log" 2>&1
tail -5 "$OUT/4_clamp.log"
timeout 150 ros2 run wr_gazebo verify_rail_motion.py > "$OUT/4_motion.log" 2>&1
tail -12 "$OUT/4_motion.log"
ok4=1
grep -q "RAIL_CLAMP_VERIFICATION_PASSED" "$OUT/4_clamp.log" || ok4=0
grep -q "RAIL_MOTION_VERIFICATION_PASSED" "$OUT/4_motion.log" || ok4=0
[[ $ok4 -eq 1 ]] && record "4 夹轨状态+轨道运动回归: PASS" \
  || record "4 夹轨状态+轨道运动回归: FAIL"
stop_all

echo "########## 5/6 分阶段进轨端到端 ##########"
L5="$OUT/5_staged_entry.log"
timeout 200 ros2 launch wr_gazebo demo_rail_transition.launch.py \
  gui:=false auto_run:=true > "$L5" 2>&1 &
for _ in $(seq 1 180); do
  grep -qE "STAGED_RUNTIME_RAIL_ENTRY_VERIFICATION_PASSED|FAIL: " "$L5" && break
  sleep 1
done
grep -E "staged entry phase|STAGED_RUNTIME_RAIL_ENTRY|FAIL: " "$L5" | head -14
grep -q "STAGED_RUNTIME_RAIL_ENTRY_VERIFICATION_PASSED" "$L5" \
  && record "5 分阶段进轨端到端: PASS" || record "5 分阶段进轨端到端: FAIL"
stop_all

echo "########## 6/6 单元测试 ##########"
./tools/stage_test.sh --packages-select wr_rail_controller wr_gazebo 2>&1 | tee "$OUT/6_tests.log" | tail -4
grep -qE "0 errors, 0 failures" "$OUT/6_tests.log" \
  && record "6 单元测试: PASS" || record "6 单元测试: FAIL"

echo
echo "################ 阶段 A 验收汇总 ################"
for line in "${RESULTS[@]}"; do echo "  $line"; done
