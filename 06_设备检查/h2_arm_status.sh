#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")/../h2_o6_pilot"
umask 077
iface="${1:-enx00e04c680568}"
if (( $# > 2 )) || [[ -n "${2:-}" && "$2" != --skip-rpc ]]; then
    echo "Usage: $0 [interface] [--skip-rpc]" >&2
    exit 2
fi
if [[ ! -x ./h2_arm_status || h2_arm_status.cpp -nt ./h2_arm_status ]]; then
    bash ./build_h2_status.sh
fi
log="../03_轨迹和日志/h2_arm_status_$(date +%Y%m%d_%H%M%S).log"
echo "LOG $log"
./h2_arm_status "$iface" "${@:2}" 2>&1 | tee "$log"
