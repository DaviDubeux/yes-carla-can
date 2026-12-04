"""
Generate data/humanoid.dbc from the joint map in humanoid/protocol.py.

Usage:
    python3 -m humanoid.generate_dbc [--out data/humanoid.dbc] [--cycle-ms 5]

Each joint gets four messages:
    <J>_MIT_CMD   ID = CAN_ID           MIT control (p_des, v_des, kp, kd, t_ff)
    <J>_POS_VEL   ID = 0x100 + CAN_ID   position-velocity mode (float32 LE)
    <J>_VEL       ID = 0x200 + CAN_ID   velocity mode (float32 LE)
    <J>_FB        ID = MST_ID           feedback (status, id, pos, vel, torque, temps)
Scaling factors come from the joint's model limits, so a DBC only fits motors whose
PMAX/VMAX/TMAX registers match MODEL_LIMITS.
"""
import argparse
from pathlib import Path

from .protocol import JOINTS, KP_MAX, KD_MAX, STATUS_CODES, POS_VEL_OFFSET, VEL_OFFSET

HEADER = """VERSION "1.0"
NS_ :
    NS_DESC_
    CM_
    BA_DEF_
    BA_
    VAL_
    BA_DEF_DEF_
    SIG_VALTYPE_

BS_:
"""


def _num(x):
    return f"{x:.12g}"


def _uint_sig(name, start, bits, lo, hi, unit, rx):
    """Big-endian (Motorola, @0) unsigned field linearly mapped onto [lo, hi]."""
    factor = (hi - lo) / ((1 << bits) - 1)
    return f' SG_ {name} : {start}|{bits}@0+ ({_num(factor)},{_num(lo)}) [{_num(lo)}|{_num(hi)}] "{unit}" {rx}'


def build_dbc(joints, cycle_ms):
    out = [HEADER, "BU_: MASTER " + " ".join(j.name for j in joints), ""]
    comments, cycles, valtypes, vals = [], [], [], []

    for j in joints:
        pmax, vmax, tmax = j.limits
        mit_id, pv_id, v_id, fb_id = j.can_id, POS_VEL_OFFSET + j.can_id, VEL_OFFSET + j.can_id, j.master_id
        n = j.name

        out += [
            f"BO_ {mit_id} {n}_MIT_CMD: 8 MASTER",
            _uint_sig(f"{n}_MIT_P_DES", 7, 16, -pmax, pmax, "rad", n),
            _uint_sig(f"{n}_MIT_V_DES", 23, 12, -vmax, vmax, "rad/s", n),
            _uint_sig(f"{n}_MIT_KP", 27, 12, 0, KP_MAX, "", n),
            _uint_sig(f"{n}_MIT_KD", 47, 12, 0, KD_MAX, "", n),
            _uint_sig(f"{n}_MIT_T_FF", 51, 12, -tmax, tmax, "N.m", n),
            "",
            f"BO_ {pv_id} {n}_POS_VEL: 8 MASTER",
            f' SG_ {n}_PV_P_DES : 0|32@1- (1,0) [{_num(-pmax)}|{_num(pmax)}] "rad" {n}',
            f' SG_ {n}_PV_V_DES : 32|32@1- (1,0) [{_num(-vmax)}|{_num(vmax)}] "rad/s" {n}',
            "",
            f"BO_ {v_id} {n}_VEL: 8 MASTER",
            f' SG_ {n}_VEL_V_DES : 0|32@1- (1,0) [{_num(-vmax)}|{_num(vmax)}] "rad/s" {n}',
            "",
            f"BO_ {fb_id} {n}_FB: 8 {n}",
            f' SG_ {n}_FB_STATUS : 7|4@0+ (1,0) [0|15] "" MASTER',
            f' SG_ {n}_FB_ID : 3|4@0+ (1,0) [0|15] "" MASTER',
            _uint_sig(f"{n}_FB_POS", 15, 16, -pmax, pmax, "rad", "MASTER"),
            _uint_sig(f"{n}_FB_VEL", 31, 12, -vmax, vmax, "rad/s", "MASTER"),
            _uint_sig(f"{n}_FB_TORQUE", 35, 12, -tmax, tmax, "N.m", "MASTER"),
            f' SG_ {n}_FB_T_MOS : 55|8@0+ (1,0) [0|255] "degC" MASTER',
            f' SG_ {n}_FB_T_ROTOR : 63|8@0+ (1,0) [0|255] "degC" MASTER',
            "",
        ]
        comments += [
            f'CM_ BO_ {mit_id} "{j.model} MIT command. Same ID carries system cmds FF..FF FC/FD/FE/FB (enable/disable/zero/clear).";',
            f'CM_ BO_ {fb_id} "{j.model} feedback, MST_ID 0x{fb_id:X}.";',
        ]
        cycles += [(mit_id, cycle_ms), (pv_id, 0), (v_id, 0), (fb_id, cycle_ms)]
        valtypes += [f"SIG_VALTYPE_ {pv_id} {n}_PV_P_DES : 1;", f"SIG_VALTYPE_ {pv_id} {n}_PV_V_DES : 1;",
                     f"SIG_VALTYPE_ {v_id} {n}_VEL_V_DES : 1;"]
        vals.append(f"VAL_ {fb_id} {n}_FB_STATUS " +
                    " ".join(f'{k} "{v}"' for k, v in STATUS_CODES.items()) + " ;")

    out += comments + [""]
    out += ['BA_DEF_ BO_ "GenMsgCycleTime" INT 0 10000;', "", 'BA_DEF_DEF_ "GenMsgCycleTime" 0;', ""]
    out += [f'BA_ "GenMsgCycleTime" BO_ {i} {c};' for i, c in cycles] + [""]
    out += vals + [""] + valtypes + [""]
    return "\n".join(out)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", type=Path, default=Path("data/humanoid.dbc"))
    ap.add_argument("--cycle-ms", type=int, default=5, help="MIT cmd / feedback period written to the DBC (default 5 ms = 200 Hz)")
    args = ap.parse_args()

    ids = [i for j in JOINTS for i in (j.can_id, POS_VEL_OFFSET + j.can_id, VEL_OFFSET + j.can_id, j.master_id)]
    dup = {i for i in ids if ids.count(i) > 1}
    if dup:
        raise SystemExit(f"Duplicate CAN IDs in JOINTS: {[hex(i) for i in sorted(dup)]}")
    if any(not 0 < j.can_id <= 0x7FF for j in JOINTS):
        raise SystemExit("CAN_ID must be a valid 11-bit id (0x001..0x7FF)")
    # The feedback frame's 4-bit ID nibble only holds CAN_ID & 0xF; past 15 motors it is no longer
    # unique, but motors are still told apart by their distinct MST_ID (the feedback frame id).

    args.out.write_text(build_dbc(JOINTS, args.cycle_ms))
    print(f"Wrote {args.out} ({len(JOINTS)} joints, {len(ids)} messages)")


if __name__ == "__main__":
    main()
