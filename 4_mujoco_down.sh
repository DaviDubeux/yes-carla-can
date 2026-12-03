#!/usr/bin/env bash
# Bring the MuJoCo CAN-security environment DOWN, yes-carla-can style.
# Mirrors 2_down_environment.sh / damiao_vcan_down.sh: stop the bridge, remove the vcan links
# (Linux), and clear the shared channel config. Safe to run even if nothing is up.
set -uo pipefail
cd "$(dirname "$0")"

# Stop the bridge if it's still running (foreground Ctrl+C usually handles this already).
pkill -f "mujoco_can_bridge.py" 2>/dev/null || true

if [ "$(uname -s)" = "Linux" ]; then
    VCAN="${VCAN_INTERFACE:-vcan0}"
    VCAN_ATK="${VCAN_ATTACKER:-vcan1}"
    sudo cangw -D -s "$VCAN_ATK" -d "$VCAN" -e 2>/dev/null || true
    sudo cangw -D -s "$VCAN" -d "$VCAN_ATK" -e 2>/dev/null || true
    for dev in "$VCAN" "$VCAN_ATK"; do
        ip link show "$dev" &>/dev/null && sudo ip link delete "$dev" 2>/dev/null || true
    done
    echo "[down] removed $VCAN / $VCAN_ATK"
else
    echo "[down] udp_multicast needs no teardown (no kernel state)"
fi

rm -f .can_env
echo "[down] cleared .can_env — environment is down"
