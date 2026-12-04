#!/usr/bin/env bash
# Bring up vcan0 (robot bus) and vcan1 (attacker bus, bridged into vcan0 via can-gw),
# same layout as 1_up_environment.sh but without CARLA. Linux only (vcan is a Linux kernel module).
set -euo pipefail
VCAN_INTERFACE="${1:-${VCAN_INTERFACE:-vcan0}}"
VCAN_ATTACKER="${VCAN_ATTACKER:-vcan1}"

sudo modprobe vcan
sudo modprobe can-gw
for dev in "$VCAN_INTERFACE" "$VCAN_ATTACKER"; do
    ip link show "$dev" &>/dev/null || sudo ip link add dev "$dev" type vcan
    sudo ip link set up "$dev"
done
# Attacker frames on vcan1 show up on vcan0 and candump -x labels them 'R'.
# Same bidirectional bridge as 1_up_environment.sh (delete first so re-runs don't duplicate rules).
sudo cangw -D -s "$VCAN_ATTACKER" -d "$VCAN_INTERFACE" -e 2>/dev/null || true
sudo cangw -D -s "$VCAN_INTERFACE" -d "$VCAN_ATTACKER" -e 2>/dev/null || true
sudo cangw -A -s "$VCAN_ATTACKER" -d "$VCAN_INTERFACE" -e
sudo cangw -A -s "$VCAN_INTERFACE" -d "$VCAN_ATTACKER" -e
echo "Up: $VCAN_INTERFACE (robot), $VCAN_ATTACKER -> $VCAN_INTERFACE (attacker bridge)"
echo "Next: python3 humanoid_traffic_generator.py -d 30   (and candump -x $VCAN_INTERFACE to watch)"
