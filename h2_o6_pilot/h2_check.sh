#!/bin/bash
set -eo pipefail
cd "$(dirname "$0")"
umask 077
ip route get 192.168.124.162 | grep 'dev enx00e04c680568 src 192.168.124.166'
echo 'H2 PC2 只读检查，请核对设备后在本窗口输入 SSH 密码。密码不会显示或保存。'
echo '首次观察到的主机指纹如下'
ssh-keygen -lf h2_known_hosts
{ cat <<'REMOTE'
hostname
ip -br -4 addr
ip route
cat /proc/sys/net/ipv4/ip_forward
ls /opt/ros
python3 -c 'import importlib.util; print(importlib.util.find_spec("unitree_sdk2py"))'
REMOTE
cat inspect_o6.sh
} | ssh -T -o UserKnownHostsFile="$PWD/h2_known_hosts" -o StrictHostKeyChecking=yes -o ConnectTimeout=6 -o NumberOfPasswordPrompts=3 unitree@192.168.124.162 'bash -s' | tee "h2_check_$(date +%Y%m%d_%H%M%S).log"
echo '只读检查完成，可以关闭窗口。'
