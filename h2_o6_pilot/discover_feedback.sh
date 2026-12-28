#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")"
umask 077
sdk="$HOME/g1-sdk2-cpp/thirdparty"
libs="$sdk/lib/x86_64"
g++ -std=c++17 discover_feedback.cpp -I"$sdk/include" -L"$libs" -Wl,-rpath,"$libs" -lddsc -o discover_feedback
ip route get 192.168.123.164 | grep -F '192.168.123.164 dev enx00e04c680568 '
export CYCLONEDDS_URI='<CycloneDDS><Domain><General><NetworkInterfaceAddress>enx00e04c680568</NetworkInterfaceAddress></General></Domain></CycloneDDS>'
./discover_feedback | tee "dds_$(date +%Y%m%d_%H%M%S).log"
