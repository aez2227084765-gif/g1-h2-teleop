#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")/../h2_o6_pilot"
umask 077

mode="dry"
scale="1.0"
alpha="0.35"
kp="110"
kd="2.2"
max_vel="2.5"
target="192.168.124.162"
h2_nic="enp44s0"
g1_nic="enx00e04c680568"

usage() {
    cat <<'EOF'
用法:
  1) 只读演练（默认，0 控制帧，拖动 G1 在屏幕实时看 H2 映射目标与实测对比）:
     bash 06_设备检查/g1_h2_teleop.sh

  2) G1 双臂 -> H2 双臂实时真机遥操作（50 Hz，带离合暂停、一键回位与平滑退出）:
     bash 06_设备检查/g1_h2_teleop.sh --execute [--scale 1.0] [--kp 110] [--kd 2.2] [--max-vel 2.5]

参数:
  -x, --execute        启用真机 50 Hz 实时遥操作（需 H2 处于 FSM 4 FixStand）
  --dry-run            只读演练，不发任何控制指令（默认）
  --scale <0.1..1.5>   动作缩放比例（默认 1.0，1:1 跟随）
  --alpha <0.05..1.0>  低通平滑系数（默认 0.35，越大越跟手）
  --kp <20..200>       H2 臂关节 kp（默认 110）
  --kd <0.5..8.0>      H2 臂关节 kd（默认 2.2）
  --max-vel <0.2..6.0> 单轴最大跟踪角速度 rad/s（默认 2.5 ≈ 143 deg/s）

运行中按键:
  [空格 / p] : 暂停跟随（H2 原地保持）/ 再次按下自动重锚 G1 位姿无跳变续接（离合器）
  [r]        : 平滑回到初始 FixStand 基线位姿
  [q/Ctrl+C] : 1 秒平滑卸权并 DisableArmSDK，保存完整 50 Hz CSV 退出
EOF
}

while [[ $# -gt 0 ]]; do
    case "$1" in
        -x|--execute) mode="execute"; shift ;;
        --dry-run) mode="dry"; shift ;;
        --scale) scale="$2"; shift 2 ;;
        --alpha) alpha="$2"; shift 2 ;;
        --kp) kp="$2"; shift 2 ;;
        --kd) kd="$2"; shift 2 ;;
        --max-vel) max_vel="$2"; shift 2 ;;
        -h|--help) usage; exit 0 ;;
        *) echo "未知参数: $1" >&2; usage >&2; exit 2 ;;
    esac
done

check_route() {
    local r
    r=$(ip -4 route get "$1") || r=""
    if [[ "$r" != "$1 dev $2 "* || "$r" != *" src $3 "* ]]; then
        echo "路由异常：$1 应走 $2 ($3)，实际：$r" >&2
        exit 3
    fi
    echo "$r"
}
check_route "$target" "$h2_nic" 192.168.124.199
check_route 192.168.123.164 "$g1_nic" 192.168.123.199

if [[ ! -x ./shadow_input || shadow_input.cpp -nt ./shadow_input ]]; then
    echo "正在编译本机 G1 读取器 shadow_input..."
    bash ./build_shadow.sh
fi

tmp=$(mktemp -d)
remote_dir=""
cleanup() {
    if [[ -n "$remote_dir" && "$remote_dir" == /tmp/h2_teleop_* ]]; then
        ssh -o BatchMode=yes -o ConnectTimeout=3 "unitree@$target" "rm -rf -- '$remote_dir'" 2>/dev/null || true
    fi
    rm -rf -- "$tmp"
}
trap cleanup EXIT

echo "打包并在 PC2 编译 h2_arm_teleop ($mode, kp=$kp, kd=$kd, max_vel=$max_vel)..."
tar -czf "$tmp/teleop_pkg.tgz" h2_arm_teleop.cpp -C "$HOME/g1-sdk2-cpp" include lib/x86_64 thirdparty/include thirdparty/lib/x86_64

read -r remote_dir remote_iface < <(ssh -T -o StrictHostKeyChecking=yes -o ConnectTimeout=6 "unitree@$target" '
set -eu
test "$(hostname)" = unitree-H2-pc2
test "$(uname -m)" = x86_64
iface=$(ip -o -4 addr show | awk '\''$4 ~ /^192[.]168[.]123[.]162\// {print $2}'\'')
test -n "$iface"
work=$(mktemp -d /tmp/h2_teleop_XXXXXX)
cd "$work"
tar xzf -
timeout 90 g++ -std=c++17 -O2 -Wall -Wextra -pthread h2_arm_teleop.cpp \
    -isystem include -isystem thirdparty/include -isystem thirdparty/include/ddscxx \
    -Llib/x86_64 -Lthirdparty/lib/x86_64 \
    -lunitree_sdk2 -lddscxx -lddsc -o h2_arm_teleop
echo "$work $iface"
' <"$tmp/teleop_pkg.tgz")

[[ "$remote_dir" == /tmp/h2_teleop_* && -n "$remote_iface" ]] || {
    echo "PC2 编译或网卡检测异常: dir=$remote_dir iface=$remote_iface" >&2
    exit 4
}

cat > "$tmp/run_h2.sh" <<'EOF'
#!/bin/bash
set -euo pipefail
target="$1"
remote_dir="$2"
remote_iface="$3"
mode="$4"
kp="$5"
kd="$6"
max_vel="$7"
exec ssh -T -o StrictHostKeyChecking=yes -o ConnectTimeout=6 "unitree@$target" \
    "LD_LIBRARY_PATH=$remote_dir/thirdparty/lib/x86_64 exec $remote_dir/h2_arm_teleop $remote_iface $mode $kp $kd $max_vel"
EOF
chmod +x "$tmp/run_h2.sh"

/usr/bin/python3 -B g1_h2_teleop.py "$mode" "../03_轨迹和日志" \
    --g1-iface "$g1_nic" \
    --scale "$scale" \
    --alpha "$alpha" \
    --h2-cmd "$tmp/run_h2.sh $target $remote_dir $remote_iface $mode $kp $kd $max_vel"
