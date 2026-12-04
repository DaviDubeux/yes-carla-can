#!/usr/bin/env bash
set -euo pipefail
VCAN_INTERFACE="${1:-${VCAN_INTERFACE:-vcan0}}"
VCAN_ATTACKER="${VCAN_ATTACKER:-vcan1}"
sudo cangw -D -s "$VCAN_ATTACKER" -d "$VCAN_INTERFACE" -e 2>/dev/null || true
sudo cangw -D -s "$VCAN_INTERFACE" -d "$VCAN_ATTACKER" -e 2>/dev/null || true
for dev in "$VCAN_INTERFACE" "$VCAN_ATTACKER"; do
    ip link show "$dev" &>/dev/null && sudo ip link delete "$dev"
done
echo "Removed $VCAN_INTERFACE and $VCAN_ATTACKER"
