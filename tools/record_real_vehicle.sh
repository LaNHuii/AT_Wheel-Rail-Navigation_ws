#!/usr/bin/env bash

# 记录轨道识别、定位和电控联调所需的最小真车数据集。
set -euo pipefail

output="${1:-wr_sensor_$(date +%Y%m%d_%H%M%S)}"
storage="${WR_ROSBAG_STORAGE:-sqlite3}"
if [[ "$output" == --help ]]; then echo "用法: $0 [输出目录]，WR_DRY_RUN=1 可只预览"; exit 0; fi
export PATH=/usr/bin:/bin:$PATH
unset PYTHONHOME PYTHONPATH
set +u
source /opt/ros/humble/setup.bash
set -u
cmd=(ros2 bag record \
  --output "${output}" \
  --storage "${storage}" \
  --qos-profile-overrides-path "$(dirname "$0")/record_qos.yaml" \
  --compression-mode file \
  --compression-format zstd \
  /livox/lidar \
  /imu/data_raw \
  /imu/status \
  /chassis_state \
  /wheel/odometry \
  /odometry/filtered \
  /tf \
  /tf_static \
  /local_safety_state \
  /local_traversability \
  /local_obstacle_grid \
  /rail_entry_estimate \
  /rail_engagement_state \
  /rail_clamp_feedback \
  /system_health \
  /tracked_person \
  /person_follow_status \
  /cmd_vel_selected \
  /cmd_vel_chassis /livox/imu /reverse_exit_evidence /global_pose /amcl_pose \
  /global_localization_status /home_pose /return_home_request /return_home_status \
  /mission_complete /battery_low /cmd_vel_navigation /cmd_vel_follow /scan /plan)
if [[ "${WR_DRY_RUN:-0}" == 1 ]]; then printf "%q " "${cmd[@]}"; echo; exit 0; fi
"${cmd[@]}"
