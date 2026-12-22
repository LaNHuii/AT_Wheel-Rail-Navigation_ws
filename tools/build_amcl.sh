#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
mkdir -p log
prefix=/opt/ros/humble
inc=()
for d in "$prefix"/include/*/; do inc+=("-I$d"); done
g++ -O2 -shared -fPIC -std=c++17 -I"$prefix/include" "${inc[@]}" -I/usr/include/eigen3 \
 tools/amcl_replay.cpp -L"$prefix/lib" -lsensors_lib -lmotions_lib -lpf_lib -lmap_lib -o log/amcl_replay.so
