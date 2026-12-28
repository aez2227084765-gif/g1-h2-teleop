#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")/../h2_o6_pilot"
umask 077
ip route get 192.168.123.162 | grep -F '192.168.123.162 dev enx00e04c680568 '
{
cat <<'REMOTE'
set -euo pipefail
test "$(hostname)" = unitree-H2-pc2
cd "$HOME/brainco_hand_service"
work=$(mktemp -d)
trap 'rm -rf -- "$work"' EXIT
cat > "$work/read.cpp" <<'END_CPP'
REMOTE
cat revo_stream.cpp
cat <<'REMOTE'
END_CPP
lib="$PWD/lib/$(uname -m)"
g++ -std=c++17 "$work/read.cpp" -Iinclude -L"$lib" -Wl,-rpath,"$lib" -lbc_stark_sdk -o "$work/read"
test "$(readlink -f /dev/ttyUN0)" = /dev/ttyACM0
test "$(readlink -f /dev/ttyUN1)" = /dev/ttyACM2
for port in /dev/ttyUN0 /dev/ttyUN1; do test -c "$port" && test -r "$port" && test -w "$port" || exit 2; done
command -v fuser >/dev/null
exec 9<"$HOME/brainco_hand_service"
flock -n 9 || exit 3
if pgrep -x brainco_hand_se >/dev/null || fuser /dev/ttyACM0 /dev/ttyACM2; then
    echo "Serial device or service busy. Skipping." >&2
    exit 3
fi
timeout 40 "$work/read"
REMOTE
} | ssh -T -o StrictHostKeyChecking=yes -o ConnectTimeout=6 -o NumberOfPasswordPrompts=1 unitree@192.168.123.162 'bash -s' | /usr/bin/python3 -B revo_view.py ../03_轨迹和日志
