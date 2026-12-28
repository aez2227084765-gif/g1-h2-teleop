#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")/../h2_o6_pilot"
umask 077

mode="dry"
side="left"
finger="index"
delta="50"
speed="150"

usage() {
    cat <<'EOF'
用法:
  1) 只读预检（默认，0 写入指令，仅核验 PC2 双手硬件、归一化模式、Turbo 状态、10 帧静止基线及目标边界）:
     bash 06_设备检查/revo_nudge.sh [--side left|right] [--finger index|middle|ring|pinky|thumb|thumb_aux] [--delta 50] [--speed 150]

  2) 真机单指微动闭环验证（需显式传入 --execute 并在终端交互输入 MOVE 确认；幅度限制 |delta|∈[10,100]，自动回零并带过流/堵转/串扰急停）:
     bash 06_设备检查/revo_nudge.sh --execute --side left --finger index --delta 50 --speed 150
EOF
}

while [[ $# -gt 0 ]]; do
    case "$1" in
        -x|--execute) mode="execute"; shift ;;
        --dry-run) mode="dry"; shift ;;
        -s|--side) [[ $# -ge 2 ]] || { echo "$1 缺少参数值 (left|right)" >&2; exit 2; }; side="$2"; shift 2 ;;
        -f|--finger) [[ $# -ge 2 ]] || { echo "$1 缺少参数值" >&2; exit 2; }; finger="$2"; shift 2 ;;
        -d|--delta) [[ $# -ge 2 ]] || { echo "$1 缺少参数值" >&2; exit 2; }; delta="$2"; shift 2 ;;
        -v|--speed) [[ $# -ge 2 ]] || { echo "$1 缺少参数值" >&2; exit 2; }; speed="$2"; shift 2 ;;
        -h|--help) usage; exit 0 ;;
        *) echo "未知参数: $1" >&2; usage >&2; exit 2 ;;
    esac
done

case "$side" in left|right) ;; *) echo "无效 --side: $side (仅支持 left|right)" >&2; exit 2 ;; esac
case "$finger" in thumb|thumb_aux|index|middle|ring|pinky) ;; *) echo "无效 --finger: $finger" >&2; exit 2 ;; esac
[[ "$delta" =~ ^-?[0-9]+$ ]] || { echo "无效 --delta: $delta" >&2; exit 2; }
[[ "$speed" =~ ^[0-9]+$ ]] || { echo "无效 --speed: $speed" >&2; exit 2; }
abs_delta="${delta#-}"
if (( abs_delta < 10 || abs_delta > 100 )); then
    echo "--delta 超出安全范围 (要求 10 <= |delta| <= 100，当前: $delta)" >&2
    exit 2
fi
if (( speed < 100 || speed > 300 )); then
    echo "--speed 超出安全范围 (要求 100 <= speed <= 300，当前: $speed)" >&2
    exit 2
fi

ip route get 192.168.123.162 | grep -F '192.168.123.162 dev enx00e04c680568 '

if [[ "$mode" == "execute" ]]; then
    if [[ ! -t 0 || ! -r /dev/tty ]]; then
        echo "拒绝执行：--execute 必须在交互式终端由操作者手动确认。" >&2
        exit 1
    fi
    cat >&2 <<EOF
================ 真机单指微动安全确认 ================
目标主机 : unitree@192.168.123.162 (unitree-H2-pc2)
目标通道 : ${side}.${finger}
目标增量 : ${delta} (SDK 0..1000 归一化原值，约全行程 $((abs_delta / 10)).$((abs_delta % 10))%)
限制速度 : ${speed} / 1000
闭环流程 : 0.5s 静止基线 -> 1.0s 单指微动 -> 1.0s 自动回基线 -> 0.5s 停机静置
安全保护 : 其余 11 通道零指令 + >15 原值串扰急停 + >500 电流急停 + 堵转急停
======================================================
确认灵巧手周围无遮挡且原厂服务已停止，输入大写 MOVE 并回车继续（其他输入取消）:
EOF
    read -r confirm < /dev/tty
    if [[ "$confirm" != "MOVE" ]]; then
        echo "已取消，未连接 PC2，未发送任何指令。" >&2
        exit 1
    fi
fi

{
cat <<'REMOTE'
set -euo pipefail
test "$(hostname)" = unitree-H2-pc2
cd "$HOME/brainco_hand_service"
work=$(mktemp -d)
trap 'rm -rf -- "$work"' EXIT
cat > "$work/nudge.cpp" <<'END_CPP'
REMOTE
cat revo_nudge.cpp
cat <<REMOTE
END_CPP
lib="\$PWD/lib/\$(uname -m)"
g++ -std=c++17 "\$work/nudge.cpp" -Iinclude -L"\$lib" -Wl,-rpath,"\$lib" -lbc_stark_sdk -o "\$work/nudge"
test "\$(readlink -f /dev/ttyUN0)" = /dev/ttyACM0
test "\$(readlink -f /dev/ttyUN1)" = /dev/ttyACM2
for port in /dev/ttyUN0 /dev/ttyUN1; do test -c "\$port" && test -r "\$port" && test -w "\$port" || exit 2; done
command -v fuser >/dev/null
exec 9<"\$HOME/brainco_hand_service"
flock -n 9 || exit 3
if pgrep -x brainco_hand_se >/dev/null || fuser /dev/ttyACM0 /dev/ttyACM2; then
    echo "Serial device or service busy. Skipping." >&2
    exit 3
fi
timeout 15 "\$work/nudge" "$mode" "$side" "$finger" "$delta" "$speed"
REMOTE
} | ssh -T -o StrictHostKeyChecking=yes -o ConnectTimeout=6 -o NumberOfPasswordPrompts=1 unitree@192.168.123.162 'bash -s' | /usr/bin/python3 -B revo_nudge_view.py "$mode" ../03_轨迹和日志
