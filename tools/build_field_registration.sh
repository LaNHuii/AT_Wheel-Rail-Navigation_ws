#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
mkdir -p log
lib=$(mktemp "$PWD/log/field_registration_XXXXXX.so")
trap 'rm -f "$lib"' EXIT
g++ -std=c++17 -O2 -shared -fPIC -I/usr/include/eigen3 -I/usr/include/pcl-1.12 \
  tools/field_registration.cpp -o "$lib" -lpcl_registration -lpcl_features \
  -lpcl_search -lpcl_filters -lpcl_kdtree -lpcl_common
mv "$lib" log/field_registration.so
