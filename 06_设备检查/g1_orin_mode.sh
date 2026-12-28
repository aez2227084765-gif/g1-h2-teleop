#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")/../h2_o6_pilot"
umask 077

action="${1:-status}"
case "$action" in
    status|release|restore) ;;
    -h|--help)
        echo "用法: bash 06_设备检查/g1_orin_mode.sh <status|release|restore>"
        echo "  status  : 只读查看 G1 板载运动控制服务(ai_sport)状态与 rt/lowcmd 占用情况"
        echo "  release : 释放板载 ai_sport（MotionSwitcherClient::ReleaseMode），供本机 rt/lowcmd 直控"
        echo "  restore : 恢复板载 ai_sport（SelectMode(\"ai\")，恢复服务不保证 Passive 阻尼）"
        exit 0
        ;;
    *)
        echo "未知命令: $action（应为 status / release / restore）" >&2
        exit 2
        ;;
esac

host="${G1_ORIN_HOST:-unitree@192.168.123.164}"
ctl="/tmp/ssh_g1_orin_%r_%h_%p"
ssh_opts=(-o ConnectTimeout=8 -o ControlMaster=auto -o "ControlPath=$ctl" -o ControlPersist=600)

route=$(ip -4 route get 192.168.123.164) || route=""
if [[ "$route" != "192.168.123.164 dev enx00e04c680568 "* ]]; then
    echo "G1 路由异常（期望走 enx00e04c680568）：$route" >&2
    exit 3
fi

src_hash=$(sha256sum g1_orin_mode.cpp | awk '{print substr($1,1,12)}')
remote_bin="/tmp/g1_orin_mode_${src_hash}"

build_script='
set -euo pipefail
out="$1"
sdk=""
for cand in "$HOME/g1-sdk2-cpp-test" "$HOME/g1-sdk2-cpp" "$HOME/unitree_sdk2"; do
    if [[ -f "$cand/include/unitree/robot/b2/motion_switcher/motion_switcher_client.hpp" ]]; then
        sdk="$cand"
        break
    fi
done
if [[ -z "$sdk" ]]; then
    echo "ERROR: 未在 G1 Orin 找到 unitree_sdk2 源码目录" >&2
    exit 2
fi
arch=$(uname -m)
libs="$sdk/thirdparty/lib/$arch"
tmp_cpp="${out}.cpp"
cat > "$tmp_cpp"
g++ -std=c++17 -O1 -pthread "$tmp_cpp" \
    -I"$sdk/include" -I"$sdk/thirdparty/include" -I"$sdk/thirdparty/include/ddscxx" \
    -L"$sdk/lib/$arch" -L"$libs" -Wl,-rpath,"$libs" \
    -lunitree_sdk2 -lddscxx -lddsc -o "$out"
rm -f "$tmp_cpp"
'

if ! ssh "${ssh_opts[@]}" "$host" "test -x '$remote_bin'" 2>/dev/null; then
    echo "正在 G1 板载 Orin 首次编译 MotionSwitcher 助手（后续将复用缓存）..." >&2
    quoted_build=$(python3 -c 'import shlex,sys; print(shlex.quote(sys.argv[1]))' "$build_script")
    ssh "${ssh_opts[@]}" -T "$host" "bash -c $quoted_build -- '$remote_bin'" < g1_orin_mode.cpp
fi

ssh "${ssh_opts[@]}" -T "$host" "timeout 30s '$remote_bin' eth0 '$action'"
