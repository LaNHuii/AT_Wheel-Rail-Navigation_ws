#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
mkdir -p log
prefix=/opt/ros/humble
inc=()
for d in "$prefix"/include/*/; do inc+=("-I$d"); done
g++ -O2 -std=c++17 -fPIC -shared -I"$prefix/include" "${inc[@]}" -I/usr/include/eigen3 \
 tools/nav2_grid.cpp -L"$prefix/lib" -lnav2_smac_planner -lnav2_navfn_planner -lnav2_costmap_2d_core -o log/nav2_grid.so
