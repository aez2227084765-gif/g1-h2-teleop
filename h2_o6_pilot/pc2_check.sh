#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")"
umask 077
target=192.168.123.162
ip route get "$target" | grep -F "$target dev enx00e04c680568 "
tmp=$(mktemp ./pc2.XXXXXX)
trap 'rm -f "$tmp"' EXIT
{
cat <<'REMOTE'
hostname
[ "$(hostname)" = unitree-H2-pc2 ] || exit 2
uname -mr
ip -br -4 addr
ls /opt/ros
REMOTE
cat inspect_o6.sh
echo "ls -l /dev/serial/by-path/"
cat <<'REMOTE'
echo '== ROS 2 topics visible on PC2 =='
if [ -r /opt/ros/humble/setup.bash ]; then
    source /opt/ros/humble/setup.bash
    timeout 10 ros2 topic list -t --no-daemon | grep -Ei 'hand|brainco|revo|linker|dex|lowstate|finger|o6' || echo 'No matching topics or discovery unavailable'
fi
echo '== Done =='
REMOTE
} | ssh -T -o StrictHostKeyChecking=yes -o ConnectTimeout=6 -o NumberOfPasswordPrompts=1 "unitree@$target" 'bash -s' | tee "$tmp"
grep -qx '== Done ==' "$tmp"
log="pc2_$(date +%Y%m%d_%H%M%S).log"
mv "$tmp" "$log"
echo "$PWD/$log"
