#!/bin/bash
set -eu
cd "$(dirname "$0")"/..
sdk="${1:?pass path to feat/sdk checkout sdk directory}"
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
g++ -std=c++17 -Wall -Isrc/wr_chassis_gateway/include -I"$sdk/include" tools/compare_sdk.cpp \
 src/wr_chassis_gateway/src/can_protocol.cpp "$sdk/src/protocol.cpp" "$sdk/src/error.cpp" -o "$tmp/compare"
"$tmp/compare"
