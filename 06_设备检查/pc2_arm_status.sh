#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")/../h2_o6_pilot"
umask 077
case "${1:-}" in
    --dual-wired) target=192.168.124.162; nic=enp44s0 ;;
    "") target=192.168.123.162; nic=enx00e04c680568 ;;
    *) echo "Usage: $0 [--dual-wired]" >&2; exit 2 ;;
esac
route=$(ip -4 route get "$target")
[[ "$route" == "$target dev $nic "* ]] || { echo "Unexpected PC2 route: $route" >&2; exit 3; }
echo "$route"
if [[ ! -x h2_arm_status || h2_arm_status.cpp -nt h2_arm_status ]]; then bash build_h2_status.sh; fi
log="../03_轨迹和日志/pc2_arm_status_$(date +%Y%m%d_%H%M%S).log"
echo "LOG $log"
remote='set -eu
test "$(hostname)" = unitree-H2-pc2
test "$(uname -m)" = x86_64
iface=$(ip -o -4 addr show | awk "\$4 ~ /^192[.]168[.]123[.]162\\// {print \$2}")
test -n "$iface"
echo "PC2 interface: $iface"
work=$(mktemp -d)
trap "rm -rf -- \"$work\"" EXIT
cd "$work"
tar xzf -
echo "Building read-only inspector in temporary directory..."
timeout 90 g++ -std=c++17 -pthread h2_arm_status.cpp -Iinclude -Ithirdparty/include -Ithirdparty/include/ddscxx -Llib/x86_64 -Lthirdparty/lib/x86_64 -lunitree_sdk2 -lddscxx -lddsc -o h2_arm_status
export LD_LIBRARY_PATH="$work/thirdparty/lib/x86_64"
timeout 45 ./h2_arm_status "$iface"'
tar -czf - h2_arm_status.cpp -C "$HOME/g1-sdk2-cpp" include lib/x86_64 thirdparty/include thirdparty/lib/x86_64 |
ssh -T -o StrictHostKeyChecking=yes -o ConnectTimeout=6 -o NumberOfPasswordPrompts=1 "unitree@$target" "$remote" 2>&1 | tee "$log"
