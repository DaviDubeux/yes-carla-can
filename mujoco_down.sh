#!/usr/bin/env bash
# Bring the MuJoCo CAN-security environment DOWN, yes-carla-can style.
# Mirrors 2_down_environment.sh / humanoid_vcan_down.sh: stop the bridge, remove the vcan links
# (Linux), and clear the shared channel config. Safe to run even if nothing is up.
set -uo pipefail
cd "$(dirname "$0")"

# Stop the detached plant and operator GUI. Prefer the recorded PIDs, then sweep by name.
if [ -f .mujoco_pids ]; then
    while read -r pid; do
        [ -n "$pid" ] && kill "$pid" 2>/dev/null || true
    done < .mujoco_pids
    rm -f .mujoco_pids
fi
pkill -f "mujoco_can_bridge.py" 2>/dev/null || true
pkill -f "humanoid_control_gui.py" 2>/dev/null || true
# keep plant.log / gui.log — they're the only record of why a window failed to open.
# (they're gitignored and get truncated on the next ./mujoco_up.sh)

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
