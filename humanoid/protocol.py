"""
Humanoid actuator CAN protocol — reference implementation.

Implements the Damiao (DM) MIT-mode CAN protocol used by the robot's joint motors.
Sources (checked 2026-12-03):
  - Seeed wiki, DM series:           https://wiki.seeedstudio.com/damiao_series/
  - Vendor-endorsed Python SDK:      https://github.com/cmjang/DM_Control_Python (DM_CAN.py)
  - Protocol summary w/ status codes: https://damiao-motor.jia-xie.com/concept/communication-protocol/

Frame summary (classic CAN, 11-bit IDs, 1 Mbit/s, DLC 8):

  MIT command      ID = CAN_ID (ESC_ID)          big-endian bit fields:
      B0..B1  p_des[15:0]                         16 bit over [-PMAX, PMAX]   rad
      B2      v_des[11:4]                         12 bit over [-VMAX, VMAX]   rad/s
      B3      v_des[3:0] | kp[11:8]               12 bit over [0, 500]
      B4      kp[7:0]
      B5      kd[11:4]                            12 bit over [0, 5]
      B6      kd[3:0] | t_ff[11:8]                12 bit over [-TMAX, TMAX]   N.m
      B7      t_ff[7:0]

  System command   ID = CAN_ID, payload FF FF FF FF FF FF FF <cmd>
      cmd: 0xFC enable, 0xFD disable, 0xFE set zero, 0xFB clear error
      NOTE: shares the MIT command ID. A DBC can't hold two messages on one ID, so
      these frames decode through the MIT message as saturated values. Use
      parse_system_cmd() to tell them apart.

  Position-velocity  ID = 0x100 + CAN_ID   B0..3 p_des float32 LE, B4..7 v_des float32 LE
  Velocity           ID = 0x200 + CAN_ID   B0..3 v_des float32 LE, B4..7 unused

  Feedback         ID = MST_ID (master ID)        big-endian bit fields:
      B0      status[3:0] (high nibble) | motor_id[3:0] (low nibble)
      B1..B2  pos[15:0]                           same scaling as p_des
      B3      vel[11:4]
      B4      vel[3:0] | torque[11:8]
      B5      torque[7:0]
      B6      T_MOS   (°C, uint8)
      B7      T_Rotor (°C, uint8)

Scaling: x_uint = (x - min) / (max - min) * (2^bits - 1); the SDK truncates.
Physical = raw * (max - min) / (2^bits - 1) + min  -> DBC factor/offset.
"""
from dataclasses import dataclass
from enum import IntEnum
import struct

# [PMAX rad, VMAX rad/s, TMAX N.m] — DM_CAN.py Limit_Param (factory defaults; they are
# configurable per motor in DMTool, so check your motors' registers 21/22/23 if frames look off).
MODEL_LIMITS = {
    "DM4310":     (12.5, 30.0, 10.0),
    "DM4310_48V": (12.5, 50.0, 10.0),
    "DM4340":     (12.5, 8.0, 28.0),
    "DM4340_48V": (12.5, 10.0, 28.0),
    "DM6006":     (12.5, 45.0, 20.0),
    "DM8006":     (12.5, 45.0, 40.0),
    "DM8009":     (12.5, 45.0, 54.0),
    "DM10010L":   (12.5, 25.0, 200.0),
    "DM10010":    (12.5, 20.0, 200.0),
    "DMH3510":    (12.5, 280.0, 1.0),
    "DMG6215":    (12.5, 45.0, 10.0),
    "DMH6220":    (12.5, 45.0, 10.0),
}
KP_MAX = 500.0
KD_MAX = 5.0

STATUS_CODES = {
    0x0: "DISABLED",
    0x1: "ENABLED",
    0x8: "OVER_VOLTAGE",
    0x9: "UNDER_VOLTAGE",
    0xA: "OVER_CURRENT",
    0xB: "MOS_OVER_TEMP",
    0xC: "ROTOR_OVER_TEMP",
    0xD: "LOST_COMM",
    0xE: "OVERLOAD",
}


class SystemCommand(IntEnum):
    CLEAR_ERROR = 0xFB
    ENABLE = 0xFC
    DISABLE = 0xFD
    SET_ZERO = 0xFE


POS_VEL_OFFSET = 0x100
VEL_OFFSET = 0x200


@dataclass(frozen=True)
class Joint:
    name: str       # used as DBC message/signal prefix
    model: str      # key into MODEL_LIMITS
    can_id: int     # ESC_ID: command frames go here (1..0x0F so it fits the feedback ID nibble)
    master_id: int  # MST_ID: feedback frames come from here (vendor tip: CAN_ID + 0x10, never 0)

    @property
    def limits(self):
        return MODEL_LIMITS[self.model]


# Booster T1 joint map (23 actuated joints), names matching models/T1_23dof.xml actuators so the
# MuJoCo bridge maps each one by name. CAN_IDs are 0x01..0x17; feedback (MST_ID) is spaced to a
# 0x400 base so the ids never collide with MIT (CAN_ID) / POS_VEL (0x100+) / VEL (0x200+).
#
# PLACEHOLDERS, pending the team's real Humanoid specs:
#   - `model` per joint is the smallest catalog DM whose TMAX covers the T1 MJCF forcerange
#     (N.m): head ±7, arms ±38.3, waist/hips ±68-98.8, knees ±130.5, ankle_pitch ±73.1,
#     ankle_roll ±17.2. This sets the DBC pos/vel/torque scaling — swap for the real motors
#     (and their DMTool PMAX/VMAX/TMAX) when known, then regenerate the DBC.
#   - CAN_ID / MST_ID are sequential, not the real bus addresses.
# Regenerate after editing:  python3 -m humanoid.generate_dbc
_FB_BASE = 0x400

def _t1_joint(name, model, idx):
    return Joint(name, model, idx, _FB_BASE + idx)

JOINTS = [
    _t1_joint("aahead_yaw_joint",          "DM4310",  0x01),
    _t1_joint("aahead_pitch_joint",        "DM4310",  0x02),
    _t1_joint("left_shoulder_pitch_joint", "DM8006",  0x03),
    _t1_joint("left_shoulder_roll_joint",  "DM8006",  0x04),
    _t1_joint("left_elbow_pitch_joint",    "DM8006",  0x05),
    _t1_joint("left_elbow_yaw_joint",      "DM8006",  0x06),
    _t1_joint("right_shoulder_pitch_joint","DM8006",  0x07),
    _t1_joint("right_shoulder_roll_joint", "DM8006",  0x08),
    _t1_joint("right_elbow_pitch_joint",   "DM8006",  0x09),
    _t1_joint("right_elbow_yaw_joint",     "DM8006",  0x0A),
    _t1_joint("waist_yaw_joint",           "DM10010", 0x0B),
    _t1_joint("left_hip_pitch_joint",      "DM10010", 0x0C),
    _t1_joint("left_hip_roll_joint",       "DM10010", 0x0D),
    _t1_joint("left_hip_yaw_joint",        "DM10010", 0x0E),
    _t1_joint("left_knee_pitch_joint",     "DM10010", 0x0F),
    _t1_joint("left_ankle_pitch_joint",    "DM10010", 0x10),
    _t1_joint("left_ankle_roll_joint",     "DM6006",  0x11),
    _t1_joint("right_hip_pitch_joint",     "DM10010", 0x12),
    _t1_joint("right_hip_roll_joint",      "DM10010", 0x13),
    _t1_joint("right_hip_yaw_joint",       "DM10010", 0x14),
    _t1_joint("right_knee_pitch_joint",    "DM10010", 0x15),
    _t1_joint("right_ankle_pitch_joint",   "DM10010", 0x16),
    _t1_joint("right_ankle_roll_joint",    "DM6006",  0x17),
]


# ---------------------------------------------------------------------------
# Reference scaling — mirrors DM_CAN.py (truncating), with the clamp the SDK
# intends but doesn't actually apply (its LIMIT_MIN_MAX returns nothing).
# ---------------------------------------------------------------------------

def float_to_uint(x, x_min, x_max, bits):
    x = min(max(x, x_min), x_max)
    return int((x - x_min) / (x_max - x_min) * ((1 << bits) - 1))


def uint_to_float(x, x_min, x_max, bits):
    return x / ((1 << bits) - 1) * (x_max - x_min) + x_min


def pack_mit_cmd(joint, p_des, v_des, kp, kd, t_ff):
    pmax, vmax, tmax = joint.limits
    p = float_to_uint(p_des, -pmax, pmax, 16)
    v = float_to_uint(v_des, -vmax, vmax, 12)
    kpu = float_to_uint(kp, 0, KP_MAX, 12)
    kdu = float_to_uint(kd, 0, KD_MAX, 12)
    t = float_to_uint(t_ff, -tmax, tmax, 12)
    return bytes([
        (p >> 8) & 0xFF, p & 0xFF,
        v >> 4, ((v & 0xF) << 4) | (kpu >> 8),
        kpu & 0xFF,
        kdu >> 4, ((kdu & 0xF) << 4) | (t >> 8),
        t & 0xFF,
    ])


def unpack_mit_cmd(joint, data):
    pmax, vmax, tmax = joint.limits
    p = (data[0] << 8) | data[1]
    v = (data[2] << 4) | (data[3] >> 4)
    kpu = ((data[3] & 0xF) << 8) | data[4]
    kdu = (data[5] << 4) | (data[6] >> 4)
    t = ((data[6] & 0xF) << 8) | data[7]
    return {
        "p_des": uint_to_float(p, -pmax, pmax, 16),
        "v_des": uint_to_float(v, -vmax, vmax, 12),
        "kp": uint_to_float(kpu, 0, KP_MAX, 12),
        "kd": uint_to_float(kdu, 0, KD_MAX, 12),
        "t_ff": uint_to_float(t, -tmax, tmax, 12),
    }


def pack_feedback(joint, status, pos, vel, torque, t_mos, t_rotor):
    pmax, vmax, tmax = joint.limits
    p = float_to_uint(pos, -pmax, pmax, 16)
    v = float_to_uint(vel, -vmax, vmax, 12)
    t = float_to_uint(torque, -tmax, tmax, 12)
    return bytes([
        ((status & 0xF) << 4) | (joint.can_id & 0xF),
        (p >> 8) & 0xFF, p & 0xFF,
        v >> 4, ((v & 0xF) << 4) | (t >> 8),
        t & 0xFF,
        int(t_mos) & 0xFF, int(t_rotor) & 0xFF,
    ])


def unpack_feedback(joint, data):
    pmax, vmax, tmax = joint.limits
    p = (data[1] << 8) | data[2]
    v = (data[3] << 4) | (data[4] >> 4)
    t = ((data[4] & 0xF) << 8) | data[5]
    return {
        "status": data[0] >> 4,
        "motor_id": data[0] & 0xF,
        "pos": uint_to_float(p, -pmax, pmax, 16),
        "vel": uint_to_float(v, -vmax, vmax, 12),
        "torque": uint_to_float(t, -tmax, tmax, 12),
        "t_mos": data[6],
        "t_rotor": data[7],
    }


def system_cmd_payload(cmd):
    return bytes([0xFF] * 7 + [int(cmd)])


def parse_system_cmd(data):
    """Return the SystemCommand if `data` is an enable/disable/zero/clear frame, else None."""
    if len(data) == 8 and all(b == 0xFF for b in data[:7]):
        try:
            return SystemCommand(data[7])
        except ValueError:
            return None
    return None


def pack_pos_vel(p_des, v_des):
    return struct.pack("<ff", p_des, v_des)


def pack_vel(v_des):
    return struct.pack("<f", v_des) + bytes(4)
