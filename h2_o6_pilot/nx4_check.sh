#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")"
umask 077
target=192.168.123.164
ip route get "$target" | grep -F "$target dev enx00e04c680568 "
tmp=$(mktemp ./nx4.XXXXXX)
trap 'rm -f "$tmp"' EXIT
{
cat <<'REMOTE'
hostname
[ "$(hostname)" = unitree-H2-nx4 ] || exit 2
uname -mr
ip -br -4 addr
ls /opt/ros
REMOTE
cat inspect_o6.sh
cat <<'REMOTE'
echo '== ROS 2 topics visible on NX4 =='
if [ -r /opt/ros/foxy/setup.bash ]; then
    source /opt/ros/foxy/setup.bash
    timeout 10 ros2 topic list -t --no-daemon | grep -Ei 'hand|brainco|revo|linker|dex|lowstate|finger|o6' || echo 'No matching topics or discovery unavailable'
fi
echo '== Done =='
REMOTE
} | ssh -T -o StrictHostKeyChecking=yes -o ConnectTimeout=6 -o NumberOfPasswordPrompts=1 "unitree@$target" 'bash -s' | tee "$tmp"
grep -qx '== Done ==' "$tmp"
log="nx4_$(date +%Y%m%d_%H%M%S).log"
mv "$tmp" "$log"
echo "$PWD/$log"
