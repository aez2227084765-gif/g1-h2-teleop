#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")/../h2_o6_pilot"
umask 077

mode="dry"
speed="200"

usage() {
    cat <<'EOF'
用法:
  1) 只读演练（默认，0 写入指令，连接 PC2 实时显示 20Hz 双手反馈，按键仅驱动本地虚拟目标条对比）:
     bash 06_设备检查/revo_keyboard.sh

  2) 真机键盘双手遥操作（必须显式传入 --execute 并在终端输入 TELEOP 确认；带安全软限位、步长限速、600ms 断流自动停机、过流/堵转停机）:
     bash 06_设备检查/revo_keyboard.sh --execute [-v 200]

交互按键（SSH 连通并显示面板后生效）:
  1-6 : 单选拇指/拇指辅助/食指(默认)/中指/无名指/小指
  9   : 选择四指联动（食指~小指，不含拇指）
  0   : 选择全部六通道
  A/S : 左手 张开(-步长) / 闭合(+步长)
  K/L : 右手 张开(-步长) / 闭合(+步长)
  [/] : 切换步长 (10 / 25[默认] / 50)
  R   : 所有动过的通道平滑恢复初始基线姿态
  空格: 立即急停释放电机并锁定输入（回车解锁）
  Q   : 安全停机释放电机并保存 CSV 退出
EOF
}

while [[ $# -gt 0 ]]; do
    case "$1" in
        -x|--execute) mode="execute"; shift ;;
        --dry-run) mode="dry"; shift ;;
        -v|--speed) [[ $# -ge 2 ]] || { echo "$1 缺少参数值 (100..350)" >&2; exit 2; }; speed="$2"; shift 2 ;;
        -h|--help) usage; exit 0 ;;
        *) echo "未知参数: $1" >&2; usage >&2; exit 2 ;;
    esac
done

[[ "$speed" =~ ^[0-9]+$ ]] || { echo "无效 --speed: $speed" >&2; exit 2; }
if (( speed < 100 || speed > 350 )); then
    echo "--speed 超出安全范围 (要求 100 <= speed <= 350，当前: $speed)" >&2
    exit 2
fi

ip route get 192.168.123.162 | grep -F '192.168.123.162 dev enx00e04c680568 '

if [[ "$mode" == "execute" ]]; then
    if [[ ! -t 0 || ! -r /dev/tty ]]; then
        echo "拒绝执行：--execute 必须在交互式终端由操作者手动确认。" >&2
        exit 1
    fi
    cat >&2 <<EOF
================ 真机键盘双手遥操作安全确认 ================
目标主机 : unitree@192.168.123.162 (unitree-H2-pc2)
默认选择 : 3.食指（按 1-6 切单指，9 切四指，0 切全通道；步长默认 25）
软限位   : 拇指/拇指辅助 [20, 550]  |  食指~小指 [20, 850]
限制速度 : ${speed} / 1000（单帧斜率上限 50 / 50ms，未改动通道 0 指令）
安全保护 : 600ms 心跳/SSH断流自动停机 + >550 过流急停 + 堵转急停 + 空格一键急停
============================================================
确认双手周围无遮挡且原厂服务已停止，输入大写 TELEOP 并回车继续（其他输入取消）:
EOF
    read -r confirm < /dev/tty
    if [[ "$confirm" != "TELEOP" ]]; then
        echo "已取消，未连接 PC2，未发送任何指令。" >&2
        exit 1
    fi
fi

/usr/bin/python3 -B revo_teleop_ui.py "$mode" ../03_轨迹和日志 --speed "$speed"
