"""
End-to-end test of the MuJoCo <-> CAN bridge on an in-process virtual bus.

Proves the security-relevant loop: a spoofed *_MIT_CMD on the bus reaches data.ctrl and physically
moves the joint, and feedback frames round-trip through the DBC within range. Skips cleanly if
mujoco isn't installed so the CAN-encoding suite still runs on machines without it.
"""
import os

import pytest

can = pytest.importorskip("can")
pytest.importorskip("mujoco")

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
MODEL = os.path.join(REPO, "models", "dm_pendulum.xml")
DBC = os.path.join(REPO, "data", "damiao.dbc")


def _bridge(virtual_channel):
    from mujoco_can_bridge import MujocoCanBridge
    bus = can.Bus(interface="virtual", channel=virtual_channel, receive_own_messages=True)
    return MujocoCanBridge(MODEL, DBC, bus=bus)


def test_feedback_roundtrips_through_dbc():
    b = _bridge("fb_rt")
    b.send_master_cmd(p_des=0.0)
    b.tick()
    n = b.joint.name
    rx = next(m for m in iter(lambda: b.bus.recv(timeout=0.1), None)
              if m.arbitration_id == b.fb_msg.frame_id)
    decoded = b.db.decode_message(rx.arbitration_id, rx.data)
    status = decoded[f"{n}_FB_STATUS"]               # cantools returns a NamedSignalValue here
    assert getattr(status, "value", status) == 1     # 1 == 'ENABLED'
    assert -b.pmax <= decoded[f"{n}_FB_POS"] <= b.pmax
    b.bus.shutdown()


def test_spoofed_command_moves_the_joint():
    """The attack story: inject a MIT command, the joint tracks the spoofed setpoint."""
    b = _bridge("spoof")
    attacker = can.Bus(interface="virtual", channel="spoof", receive_own_messages=False)

    n = b.joint.name
    spoof = b.db.get_message_by_name(f"{n}_MIT_CMD")
    frame = can.Message(
        arbitration_id=spoof.frame_id,
        data=spoof.encode({f"{n}_MIT_P_DES": 1.5, f"{n}_MIT_V_DES": 0.0,
                           f"{n}_MIT_KP": 80.0, f"{n}_MIT_KD": 2.0, f"{n}_MIT_T_FF": 0.0}),
        is_extended_id=False,
    )

    start = float(b.data.qpos[0])
    for _ in range(400):                 # ~0.4 s of injected control at the bridge timestep
        attacker.send(frame)
        b.tick()
    moved = float(b.data.qpos[0])

    assert abs(moved - start) > 0.3, f"joint did not respond to spoof: {start} -> {moved}"
    assert moved > 0.3, f"joint should track positive spoof setpoint, got {moved}"
    attacker.shutdown()
    b.bus.shutdown()
