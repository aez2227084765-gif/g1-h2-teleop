#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")/../h2_o6_pilot"
umask 077

target=192.168.124.162
nic=enp44s0
case "${1:-}" in
    ""|--dual-wired) target=192.168.124.162; nic=enp44s0 ;;
    --single-123) target=192.168.123.162; nic=enx00e04c680568 ;;
    -h|--help)
        cat <<'EOF'
用法:
  bash 06_设备检查/pc2_fsm.sh              # 默认双有线模式 (enp44s0 -> 192.168.124.162)
  bash 06_设备检查/pc2_fsm.sh --single-123 # 单机直连模式 (enx00e04c680568 -> 192.168.123.162)

说明:
  在 PC2 上启动交互式 H2 FSM 切换与软件阻尼急停台（无遥控器时建议保持该终端常开）:
    [空格 / d] : 立即下发 Damp (FSM 1: Passive 阻尼，单键即时生效，无需二次确认)
    [1]        : 切到 1:Passive（阻尼，从 0:Invalid 切站立前的必经安全态）
    [4]        : 从 1:Passive 切到 4:FixStand（固定站立，需输入 YES 确认；支持 rt/arm_sdk）
    [0]        : 切回 0:Invalid (ZeroTorque，需输入 ZERO 确认；仅限吊架承重时)
    [r]        : 刷新状态与关键关节角
    [q]        : 退出控制台（不改变 H2 当前 FSM）
EOF
        exit 0
        ;;
    *) echo "Usage: $0 [--dual-wired|--single-123|-h]" >&2; exit 2 ;;
esac

if [[ ! -t 0 || ! -t 1 ]]; then
    echo "拒绝执行：pc2_fsm.sh 必须在交互式终端运行。" >&2
    exit 1
fi

route=$(ip -4 route get "$target")
[[ "$route" == "$target dev $nic "* ]] || { echo "Unexpected PC2 route: $route" >&2; exit 3; }
echo "$route"

tmp=$(mktemp -d)
ctrl="$tmp/ssh_ctrl.sock"
remote_dir=""

cleanup() {
    if [[ -S "$ctrl" ]]; then
        if [[ -n "$remote_dir" && "$remote_dir" == /tmp/h2_fsm_* ]]; then
            ssh -S "$ctrl" -o BatchMode=yes "unitree@$target" "rm -rf -- '$remote_dir'" 2>/dev/null || true
        fi
        ssh -S "$ctrl" -O exit "unitree@$target" 2>/dev/null || true
    fi
    rm -rf -- "$tmp"
}
trap cleanup EXIT

echo "打包受控 FSM 控制台源码与 SDK 依赖..."
tar -czf "$tmp/fsm_pkg.tgz" h2_fsm_console.cpp -C "$HOME/g1-sdk2-cpp" include lib/x86_64 thirdparty/include thirdparty/lib/x86_64

echo "连接 PC2 ($target)，仅需输入一次 SSH 密码..."
ssh -MNf -S "$ctrl" -o StrictHostKeyChecking=yes -o ConnectTimeout=6 -o NumberOfPasswordPrompts=1 "unitree@$target"

echo "正在 PC2 临时目录编译 h2_fsm_console（不安装软件、退出自动清理）..."
remote_dir=$(ssh -T -S "$ctrl" -o BatchMode=yes "unitree@$target" '
set -eu
test "$(hostname)" = unitree-H2-pc2
test "$(uname -m)" = x86_64
work=$(mktemp -d /tmp/h2_fsm_XXXXXX)
cd "$work"
tar xzf -
timeout 90 g++ -std=c++17 -O2 -Wall -Wextra -pthread h2_fsm_console.cpp \
    -isystem include -isystem thirdparty/include -isystem thirdparty/include/ddscxx \
    -Llib/x86_64 -Lthirdparty/lib/x86_64 \
    -lunitree_sdk2 -lddscxx -lddsc -o h2_fsm_console
echo "$work"
' <"$tmp/fsm_pkg.tgz")

[[ "$remote_dir" == /tmp/h2_fsm_* ]] || { echo "PC2 临时目录异常: $remote_dir" >&2; exit 4; }

ssh -tt -S "$ctrl" -o BatchMode=yes "unitree@$target" "
set -eu
iface=\$(ip -o -4 addr show | awk '\$4 ~ /^192[.]168[.]123[.]162\\// {print \$2}')
test -n \"\$iface\"
export LD_LIBRARY_PATH='$remote_dir/thirdparty/lib/x86_64'
exec '$remote_dir/h2_fsm_console' \"\$iface\"
"
