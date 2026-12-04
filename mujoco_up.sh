#!/usr/bin/env bash
# Bring the MuJoCo CAN-security environment UP, yes-carla-can style.
#
# Mirrors 1_up_environment.sh / humanoid_vcan_up.sh: this creates the bus, writes the shared
# channel config (.can_env) that every other terminal's script reads, then launches two DETACHED
# processes and returns the terminal to you:
#   1. the plant  (mujoco_can_bridge.py --view): a PURE bus listener. It opens the MuJoCo viewer
#      and moves the robot only according to the *_MIT_CMD frames it sees on the bus. It sends no
#      commands of its own — that is what lets a DoS flood actually starve control.
#   2. the operator GUI (humanoid_control_gui.py): a pygame window drawing the robot's joints.
#      Click a joint to select it, arrow keys change the reference command streamed to the bus.
# Both run in the background; ./mujoco_down.sh stops them. PIDs are recorded in .mujoco_pids.
#
# Transport is chosen by OS:
#   Linux  -> socketcan: real vcan0 (robot bus) + vcan1 (attacker bus) bridged with cangw,
#             so candump/cangw/labeled datasets work exactly as before.
#   macOS  -> udp_multicast: no kernel module needed; all terminals share one multicast group.
#
# Then, in OTHER terminals, run the attack / IDS scripts (they auto-read .can_env):
#   python3 humanoid_cyberattacks.py --attack spoof --p-des 2.2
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
echo

# Pick an interpreter that actually has the deps. pygame + mujoco are installed in the project's
# env (e.g. conda/venv); bare `python3` in a fresh shell is often the system/pyenv one WITHOUT them,
# which is the usual reason the windows never appear. Prefer the active env's python, then whatever
# `python3`/`python` can import pygame. Fail loudly instead of dying silently in the background.
pick_py() {
    for cand in "${CONDA_PREFIX:+$CONDA_PREFIX/bin/python}" "${VIRTUAL_ENV:+$VIRTUAL_ENV/bin/python}" "$PWD/.venv/bin/python" python3 python; do
        [ -n "$cand" ] || continue
        command -v "$cand" >/dev/null 2>&1 || continue
        if "$cand" -c "import pygame, can, cantools" >/dev/null 2>&1; then echo "$cand"; return 0; fi
    done
    return 1
}
PY="$(pick_py)" || {
    echo "[up] ERROR: no Python on PATH can 'import pygame, can, cantools'."
    echo "[up] Activate the project env first (e.g. 'conda activate <env>'), then re-run ./mujoco_up.sh,"
    echo "[up] or install deps:  pip install -r requirements.txt"
    exit 1
}
echo "[up] using interpreter: $PY"

# macOS needs mjpython (not plain python) to open the MuJoCo passive viewer (main-thread requirement);
# it ships beside the mujoco pip package. Use the mjpython next to $PY if present.
PY_PLANT="$PY"
if [ "$OS" = "Darwin" ]; then
    CAND_MJ="$(dirname "$PY")/mjpython"
    if [ -x "$CAND_MJ" ]; then PY_PLANT="$CAND_MJ"
    elif command -v mjpython >/dev/null 2>&1; then PY_PLANT="mjpython"; fi
fi

PIDFILE=".mujoco_pids"
: > "$PIDFILE"

# 1. the plant: bus-driven simulator + MuJoCo viewer. Detached, logs to plant.log.
nohup "$PY_PLANT" mujoco_can_bridge.py --view "$@" > plant.log 2>&1 &
PLANT_PID=$!
echo "$PLANT_PID" >> "$PIDFILE"
echo "[up] plant (bus-driven MuJoCo viewer) started  pid=$PLANT_PID ($PY_PLANT)  -> plant.log"

# give the plant a moment to open the viewer and join the bus before the operator starts streaming
sleep 2

# 2. the operator GUI: pygame joint panel streaming commands onto the bus. Detached, logs to gui.log.
nohup "$PY" humanoid_control_gui.py > gui.log 2>&1 &
GUI_PID=$!
echo "$GUI_PID" >> "$PIDFILE"
echo "[up] operator GUI (pygame joint panel) started  pid=$GUI_PID  -> gui.log"

# surface an early crash instead of leaving the user staring at a window that never came
sleep 1
if ! kill -0 "$GUI_PID" 2>/dev/null; then
    echo "[up] WARNING: the operator GUI exited immediately. Its error:"
    sed 's/^/[gui] /' gui.log | tail -15
fi
if ! kill -0 "$PLANT_PID" 2>/dev/null; then
    echo "[up] WARNING: the plant exited immediately. Its error:"
    sed 's/^/[plant] /' plant.log | tail -15
fi

echo
echo "[up] environment is up and detached. In OTHER terminals:"
echo "       python3 humanoid_cyberattacks.py --attack spoof --p-des 2.2"
echo "       python3 humanoid_cyberattacks.py --attack dos --hz 0"
echo "       python3 mujoco_ids_monitor.py"
echo "[up] stop everything with:  ./mujoco_down.sh"
