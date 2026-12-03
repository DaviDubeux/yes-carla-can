#!/usr/bin/env python3
"""
MuJoCo <-> virtual CAN bridge for the Damiao security platform.

This is the MuJoCo replacement for can_network/network.py:CAN_Network. It is the ONLY place the
simulator and the bus meet; attacks (inject), IDS (monitor) and parsers all attach to the bus and
never touch MuJoCo. Each control tick, for the mapped Damiao joint:

  TX  MuJoCo state (qpos/qvel/actuator torque) --> *_FB feedback frame --> bus
  RX  *_MIT_CMD frame on the bus --> MIT torque law --> data.ctrl --> mj_step

Physics is driven by whatever is on the bus — legit command or injected spoof, exactly like CARLA's
recv_msg()->apply_control(). So a spoofed *_MIT_CMD from inject_command.py lands in data.ctrl like a
real one and the joint visibly jumps in the viewer, while mujoco_ids_monitor.py flags the frame.

Mock joint: uses JOINTS[0] (a placeholder DM8009) and the already-generated data/damiao.dbc. When the
team delivers the real joint->(model, ESC_ID, MST_ID) map, edit damiao/protocol.py:JOINTS, rerun
`python3 -m damiao.generate_dbc`, and this bridge picks up the new signals unchanged.

Run (macOS or Linux), one terminal each:
    python3 mujoco_can_bridge.py --view --master sine     # physics + legit controller
    python3 inject_command.py --p-des 2.2 --hz 200        # attacker
    python3 mujoco_ids_monitor.py                         # IDS
"""
import argparse
import math
import os
import time

import can
import cantools

from can_transport import open_bus
from damiao.protocol import JOINTS, SystemCommand, parse_system_cmd

REPO_DIR = os.path.dirname(os.path.abspath(__file__))


def _clamp_to_dbc(msg_def, values):
    """Clamp each signal to its DBC [min, max] so encode() never raises on transient overshoot."""
    out = {}
    for s in msg_def.signals:
        v = values[s.name]
        if s.minimum is not None:
            v = max(s.minimum, min(s.maximum, v))
        out[s.name] = v
    return out


class MujocoCanBridge:
    def __init__(self, model_path, dbc_path, joint=None, bus=None):
        import mujoco  # imported here so the CAN-only tests don't need mujoco installed

        self.mujoco = mujoco
        self.model = mujoco.MjModel.from_xml_path(model_path)
        self.data = mujoco.MjData(self.model)

        self.db = cantools.database.load_file(dbc_path)
        self.joint = joint or JOINTS[0]
        self.pmax, self.vmax, self.tmax = self.joint.limits
        self.cmd_msg = self.db.get_message_by_name(f"{self.joint.name}_MIT_CMD")
        self.fb_msg = self.db.get_message_by_name(f"{self.joint.name}_FB")

        # single-joint slice -> MuJoCo index 0; generalise to a dict when scaling to the T1
        self.qadr = 0
        self.ctrl_adr = 0

        self.bus = bus or open_bus()
        self.enabled = True
        self.last_cmd = {"p_des": 0.0, "v_des": 0.0, "kp": 0.0, "kd": 0.0, "t_ff": 0.0}

    # -- RX: bus -> physics -------------------------------------------------
    def _drain_commands(self):
        """Read all pending frames; keep the latest MIT command (legit or injected)."""
        while True:
            msg = self.bus.recv(timeout=0)
            if msg is None:
                return
            if msg.arbitration_id != self.cmd_msg.frame_id:
                continue
            sys_cmd = parse_system_cmd(msg.data)
            if sys_cmd is not None:
                self.enabled = sys_cmd in (SystemCommand.ENABLE,)
                continue
            d = self.db.decode_message(msg.arbitration_id, msg.data)
            n = self.joint.name
            self.last_cmd = {
                "p_des": d[f"{n}_MIT_P_DES"], "v_des": d[f"{n}_MIT_V_DES"],
                "kp": d[f"{n}_MIT_KP"], "kd": d[f"{n}_MIT_KD"], "t_ff": d[f"{n}_MIT_T_FF"],
            }

    def _apply_mit(self):
        q = self.data.qpos[self.qadr]
        qd = self.data.qvel[self.qadr]
        c = self.last_cmd
        tau = c["kp"] * (c["p_des"] - q) + c["kd"] * (c["v_des"] - qd) + c["t_ff"]
        tau = max(-self.tmax, min(self.tmax, tau))
        self.data.ctrl[self.ctrl_adr] = tau if self.enabled else 0.0

    # -- TX: physics -> bus -------------------------------------------------
    def _send_feedback(self):
        n = self.joint.name
        vals = {
            f"{n}_FB_STATUS": 1 if self.enabled else 0,
            f"{n}_FB_ID": self.joint.can_id & 0xF,
            f"{n}_FB_POS": self.data.qpos[self.qadr],
            f"{n}_FB_VEL": self.data.qvel[self.qadr],
            f"{n}_FB_TORQUE": float(self.data.actuator_force[self.ctrl_adr]),
            f"{n}_FB_T_MOS": 30, f"{n}_FB_T_ROTOR": 30,
        }
        data = self.fb_msg.encode(_clamp_to_dbc(self.fb_msg, vals))
        self.bus.send(can.Message(arbitration_id=self.fb_msg.frame_id, data=data, is_extended_id=False))

    def send_master_cmd(self, p_des, v_des=0.0, kp=40.0, kd=1.0, t_ff=0.0):
        """Legit controller frame (the 'master' the real robot's control board would send).

        Applied locally AND broadcast: the transport doesn't echo our own frames, so we set it as
        the current command here and also put it on the bus for the IDS/observers. A frame received
        from another node (e.g. the attacker) overrides it in the same tick -> latest-wins, like a
        real motor driver. An external controller would just be another node and need no code here.
        """
        cmd = {"p_des": p_des, "v_des": v_des, "kp": kp, "kd": kd, "t_ff": t_ff}
        self.last_cmd = cmd
        n = self.joint.name
        vals = {f"{n}_MIT_P_DES": p_des, f"{n}_MIT_V_DES": v_des,
                f"{n}_MIT_KP": kp, f"{n}_MIT_KD": kd, f"{n}_MIT_T_FF": t_ff}
        data = self.cmd_msg.encode(_clamp_to_dbc(self.cmd_msg, vals))
        self.bus.send(can.Message(arbitration_id=self.cmd_msg.frame_id, data=data, is_extended_id=False))

    def tick(self):
        self._drain_commands()
        self._apply_mit()
        self.mujoco.mj_step(self.model, self.data)
        self._send_feedback()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--model", default=os.path.join(REPO_DIR, "models", "dm_pendulum.xml"))
    ap.add_argument("--dbc", default=os.path.join(REPO_DIR, "data", "damiao.dbc"))
    ap.add_argument("--rate", type=float, default=200.0, help="control rate Hz")
    ap.add_argument("--duration", type=float, default=0.0, help="seconds (0 = until Ctrl+C)")
    ap.add_argument("--master", choices=["off", "hold", "sine"], default="sine",
                    help="built-in legit controller: hold at 0, sine track, or off")
    ap.add_argument("--amp", type=float, default=0.6, help="sine amplitude (rad)")
    ap.add_argument("--freq", type=float, default=0.25, help="sine frequency (Hz)")
    ap.add_argument("--view", action="store_true", help="open the MuJoCo viewer")
    args = ap.parse_args()

    bridge = MujocoCanBridge(args.model, args.dbc)
    dt = 1.0 / args.rate
    print(f"[bridge] joint={bridge.joint.name} ({bridge.joint.model})  bus={bridge.bus.channel_info}  "
          f"rate={args.rate:.0f}Hz master={args.master}")

    viewer = None
    if args.view:
        from mujoco import viewer as mj_viewer
        viewer = mj_viewer.launch_passive(bridge.model, bridge.data)

    t0 = time.perf_counter()
    next_deadline = t0
    try:
        while True:
            t = time.perf_counter() - t0
            if args.duration and t >= args.duration:
                break
            if args.master == "sine":
                bridge.send_master_cmd(p_des=args.amp * math.sin(2 * math.pi * args.freq * t))
            elif args.master == "hold":
                bridge.send_master_cmd(p_des=0.0)
            bridge.tick()
            if viewer is not None:
                viewer.sync()
            next_deadline += dt
            sleep = next_deadline - time.perf_counter()
            if sleep > 0:
                time.sleep(sleep)
            else:
                next_deadline = time.perf_counter()
    except KeyboardInterrupt:
        print("\n[bridge] stopped")
    finally:
        if viewer is not None:
            viewer.close()
        bridge.bus.shutdown()


if __name__ == "__main__":
    main()
