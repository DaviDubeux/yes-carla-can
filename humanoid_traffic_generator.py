#!/usr/bin/env python3
"""
Synthetic Humanoid (DM) actuator traffic — a headless, MuJoCo-free stand-in for the robot.

Plays both sides of the bus so attacks / IDS / parsers have realistic data WITHOUT the simulator:
  - MASTER: sends ENABLE to every joint, then MIT commands tracking a sine trajectory
  - MOTORS: simulated joints (inertia + damping, MIT torque law) that answer every command
            with one feedback frame, like the real drives do; DISABLE is sent on exit.

Use this instead of ./mujoco_up.sh when you want normal background traffic or a labeled dataset
and don't need the 3D sim. The transport comes from .can_env (udp_multicast on macOS, socketcan on
Linux), same as every other script, so bring the environment up first.

All MIT / feedback payloads are encoded through the DBC (cantools), so whatever runs on
the bus is by construction what data/humanoid.dbc describes.

Examples:
    ./mujoco_up.sh   (or ./humanoid_vcan_up.sh on Linux)    # writes .can_env for the shared bus
    python3 humanoid_traffic_generator.py -d 30             # 30 s of traffic on the shared bus
    python3 humanoid_traffic_generator.py -d 30 --log traffic_logs/humanoid_normal.log
    python3 humanoid_traffic_generator.py -d 30 --no-bus --log out.log   # offline: write a log only
"""
import argparse
import math
import random
import sys
import time

import can
import cantools

from can_transport import open_bus
from humanoid.protocol import JOINTS, SystemCommand, system_cmd_payload

# Per-model plausible MIT gains / trajectory (amplitude rad, freq Hz) and rotor inertia (kg.m^2 at output).
PROFILE = {
    "DM8009": dict(kp=80.0, kd=2.0, amp=0.8, freq=0.5, inertia=0.05),
    "DM4340": dict(kp=40.0, kd=1.0, amp=0.5, freq=0.7, inertia=0.02),
    "DM4310": dict(kp=20.0, kd=0.5, amp=1.0, freq=0.4, inertia=0.01),
}
DEFAULT_PROFILE = dict(kp=30.0, kd=1.0, amp=0.5, freq=0.5, inertia=0.02)
VISCOUS = 0.05  # N.m.s/rad


class SimJoint:
    def __init__(self, joint, idx):
        self.j = joint
        self.prof = PROFILE.get(joint.model, DEFAULT_PROFILE)
        self.phase = idx * math.pi / 3
        self.pos = 0.0
        self.vel = 0.0
        self.torque = 0.0
        self.t_mos = 30.0
        self.t_rotor = 30.0
        self.status = 0  # DISABLED until ENABLE

    def command(self, t):
        p = self.prof
        w = 2 * math.pi * p["freq"]
        return {
            "p_des": p["amp"] * math.sin(w * t + self.phase),
            "v_des": p["amp"] * w * math.cos(w * t + self.phase),
            "kp": p["kp"],
            "kd": p["kd"],
            "t_ff": 0.5 * math.cos(w * t),  # crude gravity-comp feedforward
        }

    def step(self, cmd, dt, substeps=10):
        if self.status != 1:
            return
        _, _, tmax = self.j.limits
        h = dt / substeps
        for _ in range(substeps):
            tau = cmd["kp"] * (cmd["p_des"] - self.pos) + cmd["kd"] * (cmd["v_des"] - self.vel) + cmd["t_ff"]
            tau = max(-tmax, min(tmax, tau))
            acc = (tau - VISCOUS * self.vel) / self.prof["inertia"]
            self.vel += acc * h
            self.pos += self.vel * h
        self.torque = tau + random.gauss(0, 0.01 * tmax)  # current-sensor noise
        # slow first-order heating toward 30 C + k*|tau|
        self.t_mos += (30 + 15 * abs(self.torque) / tmax - self.t_mos) * dt / 20
        self.t_rotor += (30 + 25 * abs(self.torque) / tmax - self.t_rotor) * dt / 60


def clamp_to_dbc(msg_def, values):
    out = {}
    for s in msg_def.signals:
        v = values[s.name]
        if s.minimum is not None:
            v = max(s.minimum, min(s.maximum, v))
        out[s.name] = v
    return out


class Output:
    """Sends to python-can and/or writes a candump -l -x style log ('T' label = normal traffic)."""

    def __init__(self, bus, log_path, channel):
        self.bus = bus
        self.channel = channel
        self.log = open(log_path, "w") if log_path else None
        self.count = 0

    def send(self, arb_id, data, ts):
        if self.bus is not None:
            self.bus.send(can.Message(arbitration_id=arb_id, data=data, is_extended_id=False))
        if self.log:
            self.log.write(f"({ts:.6f}) {self.channel} {arb_id:03X}#{bytes(data).hex().upper()} T\n")
        self.count += 1

    def close(self):
        if self.log:
            self.log.close()
        if self.bus is not None:
            self.bus.shutdown()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("-d", "--duration", type=float, default=0, help="seconds to run (0 = until Ctrl+C)")
    ap.add_argument("--rate", type=float, default=None, help="internal control/integration rate Hz (default: from DBC cycle time)")
    ap.add_argument("--tx-rate", type=float, default=3.0,
                    help="bus transmit rate per joint, Hz (default 3, CARLA-style; 0 = every control tick)")
    ap.add_argument("--dbc", default="data/humanoid.dbc")
    ap.add_argument("--channel", default=None, help="override bus channel (default: from .can_env)")
    ap.add_argument("--interface", default=None,
                    help="override python-can interface (default: from .can_env — socketcan on Linux, "
                         "udp_multicast on macOS)")
    ap.add_argument("--log", default=None, help="also write a candump-format log here")
    ap.add_argument("--no-bus", action="store_true", help="don't open a CAN bus; only write --log (fast, timestamps synthesized)")
    ap.add_argument("--jitter-us", type=float, default=50.0, help="std dev of per-frame timing jitter in --no-bus mode")
    ap.add_argument("--seed", type=int, default=None)
    args = ap.parse_args()

    if args.no_bus and not args.log:
        ap.error("--no-bus needs --log")
    if args.no_bus and args.duration <= 0:
        ap.error("--no-bus needs a finite --duration")
    random.seed(args.seed)

    db = cantools.database.load_file(args.dbc)
    joints = [SimJoint(j, i) for i, j in enumerate(JOINTS)]
    cmd_msgs = {sj.j.name: db.get_message_by_name(f"{sj.j.name}_MIT_CMD") for sj in joints}
    fb_msgs = {sj.j.name: db.get_message_by_name(f"{sj.j.name}_FB") for sj in joints}

    rate = args.rate or 1000.0 / (cmd_msgs[joints[0].j.name].cycle_time or 5)
    dt = 1.0 / rate

    # Transport: default to the shared bus from .can_env (socketcan on Linux, udp_multicast on macOS),
    # same as every other script. --interface/--channel still force a specific backend if given.
    if args.no_bus:
        bus = None
    elif args.interface:
        bus = can.Bus(interface=args.interface, channel=args.channel)
    else:
        bus = open_bus()
    chan_label = args.channel or (str(bus.channel_info) if bus is not None else "log")
    out = Output(bus, args.log, chan_label)

    t0_wall = time.time()
    sim_clock = t0_wall  # used for --no-bus timestamps

    def now():
        return sim_clock if args.no_bus else time.time()

    def feedback(sj, ts):
        n = sj.j.name
        vals = {
            f"{n}_FB_STATUS": sj.status, f"{n}_FB_ID": sj.j.can_id & 0xF,
            f"{n}_FB_POS": sj.pos, f"{n}_FB_VEL": sj.vel, f"{n}_FB_TORQUE": sj.torque,
            f"{n}_FB_T_MOS": int(sj.t_mos), f"{n}_FB_T_ROTOR": int(sj.t_rotor),
        }
        out.send(sj.j.master_id, fb_msgs[n].encode(clamp_to_dbc(fb_msgs[n], vals)), ts)

    def tick_jitter():
        nonlocal sim_clock
        if args.no_bus:
            sim_clock += abs(random.gauss(120e-6, args.jitter_us * 1e-6))

    tx_period = (1.0 / args.tx_rate) if args.tx_rate and args.tx_rate > 0 else 0.0
    next_tx_t = 0.0

    print(f"[DM] {len(joints)} joints, integrate @ {rate:.0f} Hz, TX @ "
          f"{args.tx_rate:.1f} Hz/joint on "
          f"{'(log only)' if args.no_bus else chan_label}"
          f"{f' -> {args.log}' if args.log else ''}")

    # Enable sequence: ENABLE cmd, motor answers with feedback (now status=ENABLED).
    for sj in joints:
        out.send(sj.j.can_id, system_cmd_payload(SystemCommand.ENABLE), now())
        tick_jitter()
        sj.status = 1
        feedback(sj, now())
        tick_jitter()

    k = 0
    next_deadline = time.perf_counter()
    try:
        while args.duration <= 0 or k * dt < args.duration:
            t = k * dt
            if args.no_bus:
                sim_clock = t0_wall + t + 0.01
            # integrate every tick at the fine rate; TRANSMIT only at tx_rate (CARLA-style sparsity),
            # so the bus carries ~tx_rate*N_joints fps, not rate*N_joints.
            emit = (tx_period == 0.0) or (t + 1e-9 >= next_tx_t)
            for sj in joints:
                n = sj.j.name
                cmd = sj.command(t)
                if emit:
                    sig = {f"{n}_MIT_{key.upper()}": v for key, v in cmd.items()}
                    out.send(sj.j.can_id, cmd_msgs[n].encode(clamp_to_dbc(cmd_msgs[n], sig)), now())
                    tick_jitter()
                sj.step(cmd, dt)
                if emit:
                    feedback(sj, now())
                    tick_jitter()
            if emit and tx_period:
                next_tx_t += tx_period
            k += 1
            if not args.no_bus:
                next_deadline += dt
                sleep = next_deadline - time.perf_counter()
                if sleep > 0:
                    time.sleep(sleep)
                else:
                    next_deadline = time.perf_counter()  # fell behind; don't burst
    except KeyboardInterrupt:
        print("\n[DM] interrupted")
    finally:
        for sj in joints:
            out.send(sj.j.can_id, system_cmd_payload(SystemCommand.DISABLE), now())
            tick_jitter()
            sj.status = 0
            feedback(sj, now())
            tick_jitter()
        out.close()
        print(f"[DM] sent {out.count} frames in {k} control ticks")


if __name__ == "__main__":
    sys.exit(main())
