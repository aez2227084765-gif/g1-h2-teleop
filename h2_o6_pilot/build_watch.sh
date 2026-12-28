#!/bin/bash
set -eu
cd "$(dirname "$0")"
sdk="$HOME/g1-sdk2-cpp"
libs="$sdk/thirdparty/lib/x86_64"
g++ -std=c++17 -O2 -pthread watch_sources.cpp -I"$sdk/include" -I"$sdk/thirdparty/include" -I"$sdk/thirdparty/include/ddscxx" -L"$sdk/lib/x86_64" -L"$libs" -Wl,-rpath,"$libs" -lunitree_sdk2 -lddscxx -lddsc -o watch_sources
