#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")"
umask 077
ip route get 192.168.123.164 | grep -F '192.168.123.164 dev enx00e04c680568 '
stamp=hands_$(date +%Y%m%d_%H%M%S)
./read_hands > "$stamp.csv" 2> >(tee "$stamp.log" >&2)
wc -l "$stamp.csv"
