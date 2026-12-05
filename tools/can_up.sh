#!/usr/bin/env bash
# CAN interfeysini qaldırır (sudo tələb edir).
#   tools/can_up.sh            -> vcan0 (virtual CAN, test üçün)
#   tools/can_up.sh can0       -> real USB-CAN adapter, 1 Mbit/s (protokolun sürəti)
set -euo pipefail
IF="${1:-vcan0}"
if [[ "$IF" == vcan* ]]; then
    sudo modprobe vcan
    ip link show "$IF" >/dev/null 2>&1 || sudo ip link add dev "$IF" type vcan
    sudo ip link set up "$IF"
else
    sudo ip link set "$IF" down 2>/dev/null || true
    sudo ip link set "$IF" type can bitrate 1000000 restart-ms 100
    sudo ip link set "$IF" txqueuelen 1000
    sudo ip link set up "$IF"
fi
ip -details -brief link show "$IF"
