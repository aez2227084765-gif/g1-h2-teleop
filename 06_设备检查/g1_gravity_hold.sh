#!/bin/bash
set -euo pipefail
script_dir="$(cd "$(dirname "$0")" && pwd)"
cd "$script_dir/../h2_o6_pilot"
umask 077

mode="dry"
scale="1.08"
scale_set=0
hand_mass="0.00"
iface="enx00e04c680568"
keep_released=0
test_args=()
bilat_args=()

usage() {
    cat <<'EOF'
用法:
  1) 只读预览（默认，0 控制指令，无需 SSH，实时查看 14 关节理论重力矩）:
     bash 06_设备检查/g1_gravity_hold.sh

  2) 启动 G1 真机 500 Hz 双臂重力补偿 + 松手自动驻留（官方 rt/lowcmd 低层直控，适用于挂在支架/吊架上的 G1）:
     bash 06_设备检查/g1_gravity_hold.sh --execute [--scale 1.08] [--bilateral] [--fb-gain 1.0] [--hand-mass 0.00] [--keep-released]

说明:
  - --bilateral 开启 H2->G1 双向无传感力反馈（接收 g1_h2_teleop.sh 的 50 Hz 本机 UDP 反馈，叠加 H2 软限位墙/髋部避碰排斥/接触阻力，运行中可按 b 随时开关、按 ,/. 调增益）。
  - --drag-test 15 秒受控手动拖动测试（无位移/限速打断，保留腕部边界保护与全程 CSV 记录），默认只读。
  - --float-test 先驻留，再短时悬浮 0.85 秒，最后按实际角度恢复驻留；限时 5 秒，默认只读。
  - --auto-test 仅 AUTO，控制循环含卸载限 5 秒，默认只读。仅接受默认倍率与零附加负载。
  - 每次执行 --execute 会自动通过 SSH 调用 G1 板载 MotionSwitcherClient::ReleaseMode() 停掉 ai_sport，
    避免与 rt/lowcmd 冲突；退出时尝试恢复 ai_sport（恢复服务不保证 Passive 阻尼），加 --keep-released 则保留释放态方便连续重试。
  - 建议先跑一次 ssh-copy-id unitree@192.168.123.164 配置免密，后续全程无需输密码！
  - G1 专用接口，SPDP 发现、单播数据。启动时先检查反馈再渐入，未验证前请勿联动 H2。
  - 运行中实时按键:
      [空格]  : 一键切换 自由悬浮拖动(FLOAT) <-> 死死锁住(LOCK)
      [a]     : AUTO 模式（默认：手推悬浮拖动，松手停顿 0.16s 自动锁稳）
      [f] / [l]: 纯悬浮 / 硬锁定
      [+ / -] : 微调重力倍率 ±0.05（默认 1.00）
      [m / n] : 微调额外负载 ±0.10kg（默认 0.00kg，固定假手已计入基础模型）
      [[ / ]] : 调轻 / 调紧“手推解锁”的力度阈值
      [w]     : 开关腰部 3 轴防晃锁定（默认锁定）
      [q]     : 平滑卸载至柔和阻尼并退出（默认尝试恢复 ai_sport）
      [d]     : 立即卸载至柔和阻尼并退出
EOF
}

while [[ $# -gt 0 ]]; do
    case "$1" in
        -x|--execute) mode="execute"; shift ;;
        --auto-test|--float-test|--drag-test) [[ ${#test_args[@]} == 0 ]] || exit 2; test_args=("$1"); shift ;;
        --bilateral) bilat_args+=("--bilateral"); shift ;;
        --fb-gain) bilat_args+=("--fb-gain" "$2"); shift 2 ;;
        --fb-port) bilat_args+=("--fb-port" "$2"); shift 2 ;;
        --dry-run) mode="dry"; shift ;;
        --scale) scale="$2"; scale_set=1; shift 2 ;;
        --hand-mass) hand_mass="$2"; shift 2 ;;
        --iface) iface="$2"; shift 2 ;;
        --keep-released) keep_released=1; shift ;;
        -h|--help) usage; exit 0 ;;
        *) echo "未知参数: $1" >&2; usage >&2; exit 2 ;;
    esac
done

if (( ${#test_args[@]} && keep_released )); then echo "限时测试必须恢复原厂服务" >&2; exit 2; fi
if (( ${#test_args[@]} && scale_set == 0 )) && [[ "${test_args[0]}" != "--drag-test" ]]; then
    scale="1.00"
fi
route=$(ip -4 route get 192.168.123.164) || route=""
if [[ "$route" != "192.168.123.164 dev $iface "* ]]; then
    echo "G1 路由异常（期望走 $iface）：$route" >&2
    exit 3
fi
echo "$route"

sdk="$HOME/g1-sdk2-cpp"
libs="$sdk/thirdparty/lib/x86_64"
if [[ ! -x ./g1_gravity_hold || g1_gravity_hold.cpp -nt ./g1_gravity_hold || g1_gravity_core.hpp -nt ./g1_gravity_hold || g1_auto_candidate.hpp -nt ./g1_gravity_hold || g1_bilateral_core.hpp -nt ./g1_gravity_hold || h2_gravity.hpp -nt ./g1_gravity_hold || g1_spdp.hpp -nt ./g1_gravity_hold || g1_feedback_gate.hpp -nt ./g1_gravity_hold || ../g1-bimanual-lab/27_links.inc -nt ./g1_gravity_hold || ../g1-bimanual-lab/27_gravity.hpp -nt ./g1_gravity_hold ]]; then
    echo "正在编译本机 G1 500Hz rt/lowcmd 重力补偿控制器 g1_gravity_hold..."
    g++ -std=c++17 -O2 -Wall -Wextra -pthread g1_gravity_hold.cpp \
        -isystem "$sdk/include" -isystem "$sdk/thirdparty/include" -isystem "$sdk/thirdparty/include/ddscxx" \
        -L"$sdk/lib/x86_64" -L"$libs" -Wl,-rpath,"$libs" \
        -lunitree_sdk2 -lddscxx -lddsc -o g1_gravity_hold
fi

if [[ "$mode" == "execute" ]]; then
    echo "只读检查腕部和状态数据，检查通过后才会释放板载服务。"
    ./g1_gravity_hold "$iface" check "$scale" "$hand_mass" "${test_args[@]}"
    echo "正在检查并释放 G1 板载 ai_sport（MotionSwitcherClient::ReleaseMode）..."
    bash "$script_dir/g1_orin_mode.sh" release

    cleanup() {
        if [[ "$keep_released" -eq 0 ]]; then
            echo "正在恢复 G1 板载 ai_sport（恢复服务不保证 Passive 阻尼）..."
            bash "$script_dir/g1_orin_mode.sh" restore || { echo "警告：未确认原厂运控恢复，请核查现场状态。" >&2; exit 13; }
        else
            echo "已按 --keep-released 保持低层释放状态（如需恢复原厂运控，运行 bash 06_设备检查/g1_orin_mode.sh restore）。"
        fi
    }
    trap cleanup EXIT

    ./g1_gravity_hold "$iface" execute "$scale" "$hand_mass" "${test_args[@]}" "${bilat_args[@]}"
else
    exec ./g1_gravity_hold "$iface" dry "$scale" "$hand_mass" "${test_args[@]}" "${bilat_args[@]}"
fi
