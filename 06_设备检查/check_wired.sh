#!/bin/bash
# Local only. No network changes, DDS or robot commands.
set -eu
fail=0
check_route(){
    local route
    route=$(ip -4 route get "$1") || return 1
    echo "$route"
    if [[ "$route" != "$1 dev $2 "* || "$route" != *" src $3 "* || $(cat "/sys/class/net/$2/carrier") != 1 ]]; then
        echo "请检查网线及 $2 的连接配置" >&2
        fail=1
    fi
}
ip -4 route show default
if ! ip -4 route show default | head -1 | grep -qw wlp0s20f3; then
    echo '请核对 Wi-Fi 默认路由' >&2
    fail=1
fi
check_route 192.168.123.164 enx00e04c680568 192.168.123.199
check_route 192.168.124.162 enp44s0 192.168.124.199
if ((fail)); then exit 1; fi
echo '本机网卡与路由符合预期。未检测机器人运动状态。'
ping -c 3 -W 1 -I enp44s0 192.168.124.162
