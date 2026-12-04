"""
Humanoid DBC round-trip tests.

1. Bit layout: bytes packed by the reference (SDK-equivalent) packer decode through the DBC to
   exactly the SDK's uint_to_float values -> start bits / lengths / byte order are right.
2. Scaling: DBC encode -> decode lands within 1 LSB of the input over the whole range.
3. DBC encode vs reference packer: raw values differ by at most 1 LSB (SDK truncates, cantools rounds).
4. The generated data/humanoid.dbc on disk is in sync with the joint map.
"""
import math
import random
import struct
from pathlib import Path

import cantools
import pytest

from humanoid.generate_dbc import build_dbc
from humanoid.protocol import (
    JOINTS, KD_MAX, KP_MAX, SystemCommand, pack_feedback, pack_mit_cmd, parse_system_cmd,
    system_cmd_payload, unpack_feedback, unpack_mit_cmd,
)

DBC_PATH = Path(__file__).resolve().parent.parent / "data" / "humanoid.dbc"
N_SAMPLES = 2000


@pytest.fixture(scope="module")
def db():
    return cantools.database.load_string(build_dbc(JOINTS, 5), database_format="dbc")


def _lsb(lo, hi, bits):
    return (hi - lo) / ((1 << bits) - 1)


def _rand_cmd(j, rng):
    pmax, vmax, tmax = j.limits
    return dict(p_des=rng.uniform(-pmax, pmax), v_des=rng.uniform(-vmax, vmax),
                kp=rng.uniform(0, KP_MAX), kd=rng.uniform(0, KD_MAX), t_ff=rng.uniform(-tmax, tmax))


def _rand_fb(j, rng):
    pmax, vmax, tmax = j.limits
    return dict(status=rng.choice([0, 1, 8, 9, 0xA, 0xB, 0xC, 0xD, 0xE]),
                pos=rng.uniform(-pmax, pmax), vel=rng.uniform(-vmax, vmax),
                torque=rng.uniform(-tmax, tmax), t_mos=rng.randint(0, 255), t_rotor=rng.randint(0, 255))


def _edges(j):
    pmax, vmax, tmax = j.limits
    return [dict(p_des=s * pmax, v_des=s * vmax, kp=k, kd=d, t_ff=s * tmax)
            for s in (-1, 0, 1) for k, d in ((0, 0), (KP_MAX, KD_MAX))]


def test_dbc_file_matches_joint_map():
    assert DBC_PATH.exists(), "run: python3 -m humanoid.generate_dbc"
    assert DBC_PATH.read_text() == build_dbc(JOINTS, 5), "data/humanoid.dbc is stale, regenerate it"


def test_ids(db):
    for j in JOINTS:
        assert db.get_message_by_name(f"{j.name}_MIT_CMD").frame_id == j.can_id
        assert db.get_message_by_name(f"{j.name}_POS_VEL").frame_id == 0x100 + j.can_id
        assert db.get_message_by_name(f"{j.name}_VEL").frame_id == 0x200 + j.can_id
        assert db.get_message_by_name(f"{j.name}_FB").frame_id == j.master_id


@pytest.mark.parametrize("j", JOINTS, ids=lambda j: j.name)
def test_mit_reference_bytes_decode_exactly(db, j):
    rng = random.Random(1)
    msg = db.get_message_by_name(f"{j.name}_MIT_CMD")
    for cmd in _edges(j) + [_rand_cmd(j, rng) for _ in range(N_SAMPLES)]:
        data = pack_mit_cmd(j, **cmd)
        ref = unpack_mit_cmd(j, data)
        dec = msg.decode(data, scaling=True)
        for k, v in ref.items():
            assert math.isclose(dec[f"{j.name}_MIT_{k.upper()}"], v, abs_tol=1e-9), (k, cmd)


@pytest.mark.parametrize("j", JOINTS, ids=lambda j: j.name)
def test_mit_dbc_roundtrip(db, j):
    pmax, vmax, tmax = j.limits
    lsb = {"P_DES": _lsb(-pmax, pmax, 16), "V_DES": _lsb(-vmax, vmax, 12), "KP": _lsb(0, KP_MAX, 12),
           "KD": _lsb(0, KD_MAX, 12), "T_FF": _lsb(-tmax, tmax, 12)}
    rng = random.Random(2)
    msg = db.get_message_by_name(f"{j.name}_MIT_CMD")
    for cmd in _edges(j) + [_rand_cmd(j, rng) for _ in range(N_SAMPLES)]:
        sig = {f"{j.name}_MIT_{k.upper()}": v for k, v in cmd.items()}
        data = msg.encode(sig)
        dec = msg.decode(data)
        for k, v in cmd.items():
            assert abs(dec[f"{j.name}_MIT_{k.upper()}"] - v) <= lsb[k.upper()] / 2 + 1e-9, (k, v)
        # same raw ints as the SDK packer, give or take truncation vs rounding
        ref = pack_mit_cmd(j, **cmd)
        raw = lambda b: [(b[0] << 8) | b[1], (b[2] << 4) | (b[3] >> 4), ((b[3] & 15) << 8) | b[4],
                         (b[5] << 4) | (b[6] >> 4), ((b[6] & 15) << 8) | b[7]]
        assert all(abs(a - r) <= 1 for a, r in zip(raw(data), raw(ref))), (cmd, data.hex(), ref.hex())


@pytest.mark.parametrize("j", JOINTS, ids=lambda j: j.name)
def test_feedback_reference_bytes_decode_exactly(db, j):
    rng = random.Random(3)
    msg = db.get_message_by_name(f"{j.name}_FB")
    for fb in [_rand_fb(j, rng) for _ in range(N_SAMPLES)]:
        data = pack_feedback(j, **fb)
        ref = unpack_feedback(j, data)
        dec = msg.decode(data, decode_choices=False)
        # FB_ID is the 4-bit nibble, so it carries CAN_ID & 0xF (past 15 motors it is not unique;
        # motors are told apart by MST_ID, the feedback frame id).
        assert dec[f"{j.name}_FB_ID"] == (j.can_id & 0xF)
        for k, v in ref.items():
            if k == "motor_id":
                continue
            assert math.isclose(dec[f"{j.name}_FB_{k.upper()}"], v, abs_tol=1e-9), (k, fb)


@pytest.mark.parametrize("j", JOINTS, ids=lambda j: j.name)
def test_feedback_dbc_roundtrip(db, j):
    pmax, vmax, tmax = j.limits
    lsb = {"pos": _lsb(-pmax, pmax, 16), "vel": _lsb(-vmax, vmax, 12), "torque": _lsb(-tmax, tmax, 12)}
    rng = random.Random(4)
    msg = db.get_message_by_name(f"{j.name}_FB")
    for fb in [_rand_fb(j, rng) for _ in range(N_SAMPLES)]:
        sig = {f"{j.name}_FB_{k.upper()}": v for k, v in fb.items()} | {f"{j.name}_FB_ID": j.can_id & 0xF}
        data = msg.encode(sig)
        assert data[0] == (fb["status"] << 4) | (j.can_id & 0xF)
        dec = msg.decode(data, decode_choices=False)
        for k, v in fb.items():
            tol = lsb.get(k, 0) / 2 + 1e-9
            assert abs(dec[f"{j.name}_FB_{k.upper()}"] - v) <= tol, (k, v)


def test_status_value_table(db):
    j = JOINTS[0]
    msg = db.get_message_by_name(f"{j.name}_FB")
    data = pack_feedback(j, 0xB, 0, 0, 0, 90, 60)
    assert str(msg.decode(data)[f"{j.name}_FB_STATUS"]) == "MOS_OVER_TEMP"


@pytest.mark.parametrize("j", JOINTS, ids=lambda j: j.name)
def test_float_modes(db, j):
    pv = db.get_message_by_name(f"{j.name}_POS_VEL")
    data = pv.encode({f"{j.name}_PV_P_DES": 1.25, f"{j.name}_PV_V_DES": -3.5})
    assert data == struct.pack("<ff", 1.25, -3.5)
    v = db.get_message_by_name(f"{j.name}_VEL")
    data = v.encode({f"{j.name}_VEL_V_DES": 2.0})
    assert data[:4] == struct.pack("<f", 2.0)


def test_system_commands():
    for c in SystemCommand:
        assert parse_system_cmd(system_cmd_payload(c)) is c
    assert parse_system_cmd(pack_mit_cmd(JOINTS[0], 0, 0, 10, 1, 0)) is None
