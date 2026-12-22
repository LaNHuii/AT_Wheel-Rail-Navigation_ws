#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
mkdir -p log
prefix=/opt/ros/humble
inc=()
for d in "$prefix"/include/*/; do inc+=("-I$d"); done
g++ -O2 -std=c++17 -I"$prefix/include" "${inc[@]}" -I/usr/include/eigen3 \
 -Isrc/wr_swerve_controller/include tools/controller_replay.cpp src/wr_swerve_controller/src/swerve_kinematics.cpp \
 -L"$prefix/lib" -lnav2_costmap_2d_core -lsimple_goal_checker -lnav2_util_core -lrclcpp_lifecycle -lrclcpp \
 -lclass_loader -lament_index_cpp -lrcutils -lrcpputils -ltf2_ros -ltf2 -lconsole_bridge -ltinyxml2 -lrcl -o log/controller_replay
