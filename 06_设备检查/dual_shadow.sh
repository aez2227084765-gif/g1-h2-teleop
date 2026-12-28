#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")/../h2_o6_pilot"
umask 077
export OPENBLAS_NUM_THREADS=1
py="$HOME/.venvs/g1-bimanual/bin/python"
if [[ ${1:-} == --offline ]]; then exec "$py" -B shadow.py --offline; fi
[[ $# == 0 || ( $# == 1 && ( $1 == --check || $1 == --body ) ) ]] || { echo 'Usage: dual_shadow.sh [--offline|--check|--body]' >&2; exit 2; }
echo '检查 H2 和 G1 专用网卡（仅接收反馈）'
check_route(){
    local path
    path=$(ip -4 route get "$1") || path=""
    if [[ "$path" != "$1 dev $2 "* || "$path" != *" src $3 "* ]]; then
        echo "错误：$1 应走 $2，实际路由：$path" >&2
        if [[ "$2" == enp44s0 ]]; then
            echo "确认 H2 已接入 124 网口后执行：nmcli connection up H2-PC2-124 ifname enp44s0" >&2
        else
            echo "检查 USB 网卡、交换机与 G1 连线" >&2
        fi
        exit 3
    fi
    echo "$path"
}
check_route 192.168.124.162 enp44s0 192.168.124.199
check_route 192.168.123.164 enx00e04c680568 192.168.123.199
echo '正在编译本机只读接收器…'
bash build_shadow.sh
remote='set -eu
test "$(hostname)" = unitree-H2-pc2
iface=$(ip -o -4 addr show | awk "\$4 ~ /^192[.]168[.]123[.]162\\// {print \$2}")
test -n "$iface"
work=$(mktemp -d)
trap "rm -rf -- \"$work\"" EXIT
cd "$work"
tar xzf -
echo "PC2 $iface: building receive-only observer" >&2
timeout 90 g++ -DPC2_H2 -std=c++17 -pthread h2_o6_pilot/shadow_input.cpp -Iinclude -Ithirdparty/include -Ithirdparty/include/ddscxx -Llib/x86_64 -Lthirdparty/lib/x86_64 -lunitree_sdk2 -lddscxx -lddsc -o observer
export LD_LIBRARY_PATH="$work/thirdparty/lib/x86_64"
timeout 90 ./observer "$iface"'
# A normal 30 s run closes the SSH stream; terminate both collectors on exit.
tmp=$(mktemp -d)
trap 'if [[ -n ${pid:-} ]]; then kill "$pid" 2>/dev/null || true; fi; rm -rf -- "$tmp"' EXIT
tar -czf "$tmp/sdk.tgz" -C .. h2_o6_pilot/shadow_input.cpp g1-bimanual-lab/lowstate_reader.cpp -C "$HOME/g1-sdk2-cpp" include lib/x86_64 thirdparty/include thirdparty/lib/x86_64
if [[ ${1:-} == --check ]]; then echo '路由、编译及打包成功，未连接 SSH'; exit 0; fi
echo '准备连接 PC2，请在此输入 SSH 密码。'
mkfifo "$tmp/data"
ssh -T -o StrictHostKeyChecking=yes -o ConnectTimeout=6 -o NumberOfPasswordPrompts=1 unitree@192.168.124.162 "$remote" <"$tmp/sdk.tgz" >"$tmp/data" &
pid=$!
if [[ ${1:-} == --body ]]; then
    "$py" -B body_check.py <"$tmp/data"
else
    "$py" -B shadow.py <"$tmp/data"
fi
