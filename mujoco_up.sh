#!/usr/bin/env bash
# Bring the MuJoCo CAN-security environment UP, yes-carla-can style.
#
# Mirrors 1_up_environment.sh / damiao_vcan_up.sh: this creates the bus, writes the shared
# channel config (.can_env) that every other terminal's script reads, then runs the environment
# that connects to the simulator (the MuJoCo <-> CAN bridge). Leave this terminal running.
#
# Transport is chosen by OS:
#   Linux  -> socketcan: real vcan0 (robot bus) + vcan1 (attacker bus) bridged with cangw,
#             so candump/cangw/labeled datasets work exactly as before.
#   macOS  -> udp_multicast: no kernel module needed; all terminals share one multicast group.
#
# Then, in OTHER terminals, run the attack / IDS scripts (they auto-read .can_env):
#   python3 damiao_cyberattacks.py --attack spoof --p-des 2.2
#   python3 mujoco_ids_monitor.py
# Tear down with:  ./mujoco_down.sh
set -euo pipefail
cd "$(dirname "$0")"

OS="$(uname -s)"
ENV_FILE=".can_env"

if [ "$OS" = "Linux" ]; then
    VCAN="${VCAN_INTERFACE:-vcan0}"
    VCAN_ATK="${VCAN_ATTACKER:-vcan1}"
    sudo modprobe vcan
    sudo modprobe can-gw
    for dev in "$VCAN" "$VCAN_ATK"; do
        ip link show "$dev" &>/dev/null || sudo ip link add dev "$dev" type vcan
        sudo ip link set up "$dev"
    done
    # attacker frames on vcan1 appear on vcan0 and candump -x labels them 'R'
    sudo cangw -D -s "$VCAN_ATK" -d "$VCAN" -e 2>/dev/null || true
    sudo cangw -D -s "$VCAN" -d "$VCAN_ATK" -e 2>/dev/null || true
    sudo cangw -A -s "$VCAN_ATK" -d "$VCAN" -e
    sudo cangw -A -s "$VCAN" -d "$VCAN_ATK" -e
    cat > "$ENV_FILE" <<EOF
CAN_INTERFACE=socketcan
CAN_CHANNEL=$VCAN
CAN_ATTACKER_CHANNEL=$VCAN_ATK
EOF
    echo "[up] Linux socketcan: $VCAN (robot) + $VCAN_ATK -> $VCAN (attacker bridge)"
else
    # macOS (and any non-Linux): udp_multicast, cross-process, no root needed.
    cat > "$ENV_FILE" <<EOF
CAN_INTERFACE=udp_multicast
CAN_CHANNEL=${CAN_CHANNEL:-239.0.1.1}
CAN_PORT=${CAN_PORT:-10000}
EOF
    echo "[up] $OS udp_multicast: group ${CAN_CHANNEL:-239.0.1.1}:${CAN_PORT:-10000} (robot + attacker share it)"
fi

echo "[up] wrote $ENV_FILE  (attack/IDS terminals read it automatically)"
echo "[up] starting MuJoCo <-> CAN bridge (the simulator). Ctrl+C or ./mujoco_down.sh to stop."
echo

# The environment that connects to the simulator. Runs in the foreground, like CARLA's client.
# macOS needs mjpython to open the MuJoCo passive viewer (main-thread requirement); it ships with
# the mujoco pip package. Fall back to python3 if it's not on PATH.
PY=python3
if [ "$OS" = "Darwin" ] && command -v mjpython >/dev/null 2>&1; then
    PY=mjpython
fi
exec "$PY" mujoco_can_bridge.py --view --master sine "$@"
