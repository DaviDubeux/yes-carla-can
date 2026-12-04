# MuJoCo CAN-security environment

The MuJoCo replacement for the CARLA half of yes-carla-can. Same idea — a simulator feeds a virtual
CAN bus, attacks inject on it, an IDS reads it — but physics comes from MuJoCo and the bus speaks the
Humanoid DBC (`data/humanoid.dbc`). Runs natively on **macOS** (no Linux/SocketCAN required) and on Linux.

## What's here

| File | Role (maps to yes-carla-can) |
|---|---|
| `mujoco_up.sh` / `mujoco_down.sh` | bring the environment up / down (like `1_up`/`2_down_environment.sh`) |
| `can_transport.py` | picks the bus backend; auto-reads `.can_env` so every terminal shares one bus |
| `models/dm_pendulum.xml` | minimal 1-DoF MuJoCo stand-in for one Humanoid joint |
| `mujoco_can_bridge.py` | the bridge = MuJoCo <-> CAN (replaces `can_network/network.py:CAN_Network`) |
| `humanoid_cyberattacks.py` | attacks on the bus: `spoof` / `dos` / `replay` (like `cyberattacks_module.py`) |
| `mujoco_ids_monitor.py` | inter-arrival-time IDS on the bus (like `intrusion_detection_module.py`) |
| `tests/test_mujoco_bridge.py` | closed-loop test: a spoof physically moves the joint; feedback round-trips |

## Transport (the macOS answer)

- **macOS** → python-can `udp_multicast`: cross-process, no kernel module. All terminals share a
  multicast group. (Needs `pip install msgpack`.)
- **Linux** → `socketcan`: real `vcan0` (robot) + `vcan1` (attacker bridge), so candump/cangw and the
  labeled-dataset tooling keep working.
- `mujoco_up.sh` detects the OS, sets this up, and writes `.can_env`; the attack/IDS scripts read it
  automatically — no manual config per terminal. Override with `CAN_INTERFACE` / `CAN_CHANNEL` /
  `CAN_PORT` / `CAN_INTERFACE=virtual` (in-process, used by the tests).

## Run it (one terminal each)

```bash
pip install mujoco python-can cantools msgpack      # deps (add to your venv)

# terminal 1 — environment + simulator (opens the MuJoCo viewer)
./mujoco_up.sh
# terminal 2 — attacker: pull the joint to a spoofed angle
python3 humanoid_cyberattacks.py --attack spoof --p-des 2.2
# terminal 3 — IDS
python3 mujoco_ids_monitor.py
# when done
./mujoco_down.sh
```

Watch terminal 1: under `spoof` the pendulum jerks to the attacker's setpoint (the master no longer
controls it); the IDS in terminal 3 flags the command ID as its inter-arrival time collapses. `dos`
floods id 0x000; `replay` sniffs a window then retransmits valid frames at the wrong time.

Verified: closed-loop test passes, and the 3-process pipeline runs end-to-end over `udp_multicast`
with 0 false positives on clean traffic and reliable detection during the attack.

## Scaling to the Booster T1

1. Replace `models/dm_pendulum.xml` with the booster_gym T1 MJCF (meshes + model; no STL conversion).
2. Replace the placeholder `humanoid/protocol.py:JOINTS` with the real per-joint `(model, ESC_ID,
   MST_ID)` map, then `python3 -m humanoid.generate_dbc`.
3. In the bridge, map each MuJoCo joint/actuator index to its Humanoid joint (today it's the single
   index 0). Nothing else changes — attacks, IDS and transport are joint-agnostic.
```
