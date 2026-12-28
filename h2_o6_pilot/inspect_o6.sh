#!/bin/bash
# Read Linux metadata only. No port opens, control messages or service changes.
shopt -s nullglob
echo '== Platform =='
uname -m
if [[ -r /proc/device-tree/model ]]; then tr -d '\0' </proc/device-tree/model; echo; fi
echo '== USB products =='
for d in /sys/bus/usb/devices/*/idVendor; do
    u=${d%/*}
    echo "${u##*/} $(cat "$d"):$(cat "$u/idProduct") $(cat "$u/product" 2>/dev/null)"
done
echo '== Serial ports and USB paths =='
for t in /sys/class/tty/ttyUSB* /sys/class/tty/ttyACM*; do echo "$(basename "$t") $(readlink -f "$t")"; done
for p in /dev/ttyUSB* /dev/ttyACM* /dev/ttyTHS* /dev/serial/by-path/*; do
    echo "$p -> $(readlink -f "$p")"
    if command -v udevadm >/dev/null; then
        udevadm info -q property -n "$p" | grep -E '^ID_(VENDOR|MODEL|USB_DRIVER|PATH)='
    fi
done
echo '== SocketCAN =='
for f in /sys/class/net/*/type; do
    if [[ $(cat "$f") == 280 ]]; then
        n=$(basename "$(dirname "$f")")
        echo "$n $(readlink -f "/sys/class/net/$n")"
        if command -v ip >/dev/null; then ip -details link show dev "$n"; fi
    fi
done
echo '== Candidate processes and services =='
pattern='brainco|revo|linker|dexhand|dex_hand|hand_service|hand_driver|o6_hand|slcand|usb2can|modbus'
ps -eo pid,comm | grep -Ei "$pattern" || true
if command -v systemctl >/dev/null; then
    systemctl list-units --all --type=service --no-pager --no-legend 2>/dev/null | grep -Ei "$pattern" || true
fi
echo '== Serial port users visible without sudo =='
if command -v lsof >/dev/null; then
    for p in /dev/ttyUSB* /dev/ttyACM*; do lsof -nP "$p" 2>/dev/null | awk '{print $1,$2,$NF}'; done
fi
echo '== End =='
echo '== Installed hand services (including inactive units) =='
systemctl list-unit-files --type=service --no-pager --no-legend 2>/dev/null | grep -Ei "$pattern" || true
echo '== Existing hand software =='
for d in "$HOME"/{brainco_hand_service,linker_hand_service}; do
    if [[ -d "$d" ]]; then
        echo "$d"
        ls -1 "$d"
    fi
done
