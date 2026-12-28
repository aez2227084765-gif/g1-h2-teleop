#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")"
sdk="$HOME/g1-sdk2-cpp"
libs="$sdk/thirdparty/lib/x86_64"
g++ -std=c++17 -O2 -Wall -Wextra -pthread h2_arm_status.cpp \
    -isystem "$sdk/include" -isystem "$sdk/thirdparty/include" -isystem "$sdk/thirdparty/include/ddscxx" \
    -L"$sdk/lib/x86_64" -L"$libs" -Wl,-rpath,"$libs" \
    -lunitree_sdk2 -lddscxx -lddsc -o h2_arm_status
