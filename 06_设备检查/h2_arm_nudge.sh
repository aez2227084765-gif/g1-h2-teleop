#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")/../h2_o6_pilot"
umask 077

mode="dry"
joint="18"
delta="-20"
target="192.168.124.162"
nic="enp44s0"

usage() {
    cat <<'EOF'
用法:
  1) 只读预检（默认，0 控制帧，不调用 EnableArmSDK）:
     bash 06_设备检查/h2_arm_nudge.sh [-j 18] [-d -20]

  2) 真机单关节闭环测试（传入 --execute 直接执行）:
     bash 06_设备检查/h2_arm_nudge.sh --execute [-j 18] [-d -20]

参数:
  -j, --joint <15..28>   目标臂关节索引（默认 18 = left_elbow；25 = right_elbow）
  -d, --delta <deg>      动作幅度，1 <= |delta| <= 60（默认 -20°，左/右肘明显向上抬起 20°）
  -x, --execute          执行真机 7.5 秒五阶段闭环（weight 0->1->动作->保持->回零->0 + DisableArmSDK）
  --dry-run              仅只读预检（默认）
  --single-123           改走旧单机 192.168.123.162 / enx00e04c680568
EOF
}

while [[ $# -gt 0 ]]; do
    case "$1" in
        -x|--execute) mode="execute"; shift ;;
        --dry-run) mode="dry"; shift ;;
        -j|--joint) [[ $# -ge 2 ]] || { echo "$1 缺少参数" >&2; exit 2; }; joint="$2"; shift 2 ;;
        -d|--delta) [[ $# -ge 2 ]] || { echo "$1 缺少参数" >&2; exit 2; }; delta="$2"; shift 2 ;;
        --single-123) target="192.168.123.162"; nic="enx00e04c680568"; shift ;;
        -h|--help) usage; exit 0 ;;
        *) echo "未知参数: $1" >&2; usage >&2; exit 2 ;;
    esac
done

[[ "$joint" =~ ^[0-9]+$ ]] && (( joint >= 15 && joint <= 28 )) || {
    echo "无效 --joint: $joint（必须是 15..28 的臂关节）" >&2
    exit 2
}

/usr/bin/python3 -c "
import math, sys
v = float(sys.argv[1])
assert math.isfinite(v) and 1.0 <= abs(v) <= 60.0
" "$delta" 2>/dev/null || {
    echo "无效 --delta: $delta（要求 1.0 <= |delta| <= 60.0 度）" >&2
    exit 2
}

route=$(ip -4 route get "$target")
[[ "$route" == "$target dev $nic "* ]] || { echo "Unexpected PC2 route: $route" >&2; exit 3; }
echo "$route"

tmp=$(mktemp -d)
trap 'rm -rf -- "$tmp"' EXIT
tar -czf "$tmp/nudge_pkg.tgz" h2_arm_nudge.cpp -C "$HOME/g1-sdk2-cpp" include lib/x86_64 thirdparty/include thirdparty/lib/x86_64

remote="set -eu
test \"\$(hostname)\" = unitree-H2-pc2
test \"\$(uname -m)\" = x86_64
iface=\$(ip -o -4 addr show | awk '\$4 ~ /^192[.]168[.]123[.]162\\// {print \$2}')
test -n \"\$iface\"
work=\$(mktemp -d /tmp/h2_nudge_XXXXXX)
trap 'rm -rf -- \"\$work\"' EXIT
cd \"\$work\"
tar xzf -
echo \"PC2 \$iface: compiling h2_arm_nudge ($mode, joint=$joint, delta=${delta}deg)...\" >&2
timeout 90 g++ -std=c++17 -O2 -Wall -Wextra -pthread h2_arm_nudge.cpp \
    -isystem include -isystem thirdparty/include -isystem thirdparty/include/ddscxx \
    -Llib/x86_64 -Lthirdparty/lib/x86_64 \
    -lunitree_sdk2 -lddscxx -lddsc -o h2_arm_nudge
export LD_LIBRARY_PATH=\"\$work/thirdparty/lib/x86_64\"
timeout 40 ./h2_arm_nudge \"\$iface\" '$mode' '$joint' '$delta'"

ssh -T -o StrictHostKeyChecking=yes -o ConnectTimeout=6 "unitree@$target" "$remote" <"$tmp/nudge_pkg.tgz" |
    /usr/bin/python3 -B h2_arm_nudge_report.py "$mode" "../03_轨迹和日志"
