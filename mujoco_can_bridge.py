#!/usr/bin/env python3
"""
MuJoCo CAN plant for the Humanoid security platform.

The MuJoCo replacement for can_network/network.py:CAN_Network, and the ONLY place the simulator and
the bus meet. This is a PURE PLANT: it generates no commands of its own. It only listens to the bus
and moves the robot accordingly, so the operator (humanoid_control_gui.py) is a separate node whose
command packets ride the bus — which is what lets a DoS flood actually starve control. Each tick,
for every Humanoid joint that exists in the loaded model:

  RX  <joint>_MIT_CMD frame on the bus --> MIT torque law --> data.ctrl[actuator]
  step mj_step
  TX  MuJoCo state (qpos/qvel/actuator torque) --> <joint>_FB frame --> bus

Because physics is driven only by what is on the bus, a spoofed <joint>_MIT_CMD from
humanoid_cyberattacks.py moves the robot like a real command, and if the bus is flooded hard enough
the operator's command packets are dropped/delayed and the robot stops responding.

Joint mapping is BY NAME: each entry of humanoid/protocol.py:JOINTS whose name matches a MuJoCo
actuator is wired up; others are ignored. Same plant runs the 23-joint Booster T1
(models/T1_23dof.xml) or the 1-DoF stand-in (models/dm_pendulum.xml) with no code change.

Usually launched by mujoco_up.sh. The operator GUI, attacker and IDS run as separate processes:
    python3 humanoid_control_gui.py
    python3 humanoid_cyberattacks.py --attack spoof --joint left_knee_pitch_joint --p-des 1.5
    python3 mujoco_ids_monitor.py
"""
import argparse
import os
import time

import can
import cantools

from can_transport import open_bus
from humanoid.protocol import JOINTS, SystemCommand, parse_system_cmd

REPO_DIR = os.path.dirname(os.path.abspath(__file__))


def _clamp_to_dbc(msg_def, values):
    out = {}
    for s in msg_def.signals:
        v = values[s.name]
        if s.minimum is not None:
            v = max(s.minimum, min(s.maximum, v))
        out[s.name] = v
    return out


class _JointBinding:
    """Links one Humanoid joint to its MuJoCo actuator/joint and its DBC messages."""
    def __init__(self, joint, mj, model, db):
        self.joint = joint
        self.name = joint.name
        self.pmax, self.vmax, self.tmax = joint.limits
        self.act_id = mj.mj_name2id(model, mj.mjtObj.mjOBJ_ACTUATOR, joint.name)
        jid = int(model.actuator_trnid[self.act_id, 0])        # joint this actuator drives
        self.qadr = int(model.jnt_qposadr[jid])
        self.vadr = int(model.jnt_dofadr[jid])
        self.cmd_msg = db.get_message_by_name(f"{joint.name}_MIT_CMD")
        self.fb_msg = db.get_message_by_name(f"{joint.name}_FB")
        self.last_cmd = {"p_des": 0.0, "v_des": 0.0, "kp": 0.0, "kd": 0.0, "t_ff": 0.0}


class MujocoCanBridge:
    def __init__(self, model_path, dbc_path, bus=None):
        import mujoco  # imported here so the CAN-only tests don't need mujoco installed

        self.mujoco = mujoco
        self.model = mujoco.MjModel.from_xml_path(model_path)
        self.data = mujoco.MjData(self.model)
        self.db = cantools.database.load_file(dbc_path)

        # wire up only the JOINTS that exist as actuators in this model
        self.bindings = []
        for j in JOINTS:
            if mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_ACTUATOR, j.name) >= 0:
                self.bindings.append(_JointBinding(j, mujoco, self.model, self.db))
        if not self.bindings:
            raise RuntimeError(
                f"No JOINTS match actuators in {os.path.basename(model_path)}. "
                f"Model actuators: {[self.model.actuator(i).name for i in range(self.model.nu)]}")
        self._by_cmd_id = {b.cmd_msg.frame_id: b for b in self.bindings}
        self.enabled = True

        self.bus = bus or open_bus()

        # single-joint convenience (used by the 1-DoF test)
        b0 = self.bindings[0]
        self.joint, self.pmax, self.vmax, self.tmax = b0.joint, b0.pmax, b0.vmax, b0.tmax
        self.cmd_msg, self.fb_msg, self.qadr, self.ctrl_adr = b0.cmd_msg, b0.fb_msg, b0.qadr, b0.act_id

    # -- RX: bus -> physics -------------------------------------------------
    def _drain_commands(self):
        while True:
            msg = self.bus.recv(timeout=0)
            if msg is None:
                return
            b = self._by_cmd_id.get(msg.arbitration_id)
            if b is None:
                continue
            sys_cmd = parse_system_cmd(msg.data)
            if sys_cmd is not None:
                self.enabled = sys_cmd == SystemCommand.ENABLE
                continue
            d = self.db.decode_message(msg.arbitration_id, msg.data)
            n = b.name
            b.last_cmd = {"p_des": d[f"{n}_MIT_P_DES"], "v_des": d[f"{n}_MIT_V_DES"],
                          "kp": d[f"{n}_MIT_KP"], "kd": d[f"{n}_MIT_KD"], "t_ff": d[f"{n}_MIT_T_FF"]}

    def _apply_mit(self):
        for b in self.bindings:
            c = b.last_cmd
            q, qd = self.data.qpos[b.qadr], self.data.qvel[b.vadr]
            tau = c["kp"] * (c["p_des"] - q) + c["kd"] * (c["v_des"] - qd) + c["t_ff"]
            tau = max(-b.tmax, min(b.tmax, tau))
            self.data.ctrl[b.act_id] = tau if self.enabled else 0.0

    # -- TX: physics -> bus -------------------------------------------------
    def _send_feedback(self):
        for b in self.bindings:
            n = b.name
            vals = {
                f"{n}_FB_STATUS": 1 if self.enabled else 0,
                f"{n}_FB_ID": b.joint.can_id & 0xF,
                f"{n}_FB_POS": self.data.qpos[b.qadr],
                f"{n}_FB_VEL": self.data.qvel[b.vadr],
                f"{n}_FB_TORQUE": float(self.data.actuator_force[b.act_id]),
                f"{n}_FB_T_MOS": 30, f"{n}_FB_T_ROTOR": 30,
            }
            data = b.fb_msg.encode(_clamp_to_dbc(b.fb_msg, vals))
            self.bus.send(can.Message(arbitration_id=b.fb_msg.frame_id, data=data, is_extended_id=False))

    def tick(self):
        self._drain_commands()
        self._apply_mit()
        self.mujoco.mj_step(self.model, self.data)
        self._send_feedback()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--model", default=os.path.join(REPO_DIR, "models", "T1_23dof.xml"))
    ap.add_argument("--dbc", default=os.path.join(REPO_DIR, "data", "humanoid.dbc"))
    ap.add_argument("--rate", type=float, default=200.0, help="control rate Hz")
    ap.add_argument("--duration", type=float, default=0.0, help="seconds (0 = until Ctrl+C)")
    ap.add_argument("--view", action="store_true", help="open the MuJoCo viewer")
    args = ap.parse_args()

    bridge = MujocoCanBridge(args.model, args.dbc)
    dt = 1.0 / args.rate
    print(f"[plant] model={os.path.basename(args.model)}  joints wired={len(bridge.bindings)}/"
          f"{len(JOINTS)}  bus={bridge.bus.channel_info}  rate={args.rate:.0f}Hz  (bus-driven; no master)")

    viewer = None
    if args.view:
        from mujoco import viewer as mj_viewer
        viewer = mj_viewer.launch_passive(bridge.model, bridge.data)

    t0 = time.perf_counter()
    next_deadline = t0
    try:
        while True:
            if args.duration and time.perf_counter() - t0 >= args.duration:
                break
            bridge.tick()
            if viewer is not None:
                if not viewer.is_running():
                    break
                viewer.sync()
            next_deadline += dt
            sleep = next_deadline - time.perf_counter()
            if sleep > 0:
                time.sleep(sleep)
            else:
                next_deadline = time.perf_counter()
    except KeyboardInterrupt:
        print("\n[plant] stopped")
    finally:
        if viewer is not None:
            viewer.close()
        bridge.bus.shutdown()


if __name__ == "__main__":
    main()
