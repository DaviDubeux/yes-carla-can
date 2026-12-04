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
DBC = os.path.join(REPO, "data", "humanoid.dbc")


def _bridge(virtual_channel):
    from mujoco_can_bridge import MujocoCanBridge
    bus = can.Bus(interface="virtual", channel=virtual_channel, receive_own_messages=True)
    return MujocoCanBridge(MODEL, DBC, bus=bus)


def test_feedback_roundtrips_through_dbc():
    b = _bridge("fb_rt")
    n = b.joint.name
    # the plant is now command-driven: put a hold-at-zero MIT_CMD on the bus, then tick.
    cmd = b.db.get_message_by_name(f"{n}_MIT_CMD")
    b.bus.send(can.Message(
        arbitration_id=cmd.frame_id, is_extended_id=False,
        data=cmd.encode({f"{n}_MIT_P_DES": 0.0, f"{n}_MIT_V_DES": 0.0,
                         f"{n}_MIT_KP": 0.0, f"{n}_MIT_KD": 0.0, f"{n}_MIT_T_FF": 0.0})))
    b.tick()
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


# A floating base (free joint) shifts every joint's qpos/qvel index — the exact case the real T1
# (models/T1_23dof.xml) hits. We can't load the T1 here without its meshes, so this synthetic model
# with a free base + two real T1 joint names proves the per-joint qpos/dof addressing and that a
# spoof hits only the targeted joint.
_FREEBASE_MJCF = """
<mujoco model="freebase2">
  <option timestep="0.001" gravity="0 0 0"/>
  <worldbody>
    <body name="base" pos="0 0 1">
      <freejoint/>
      <geom type="box" size="0.1 0.1 0.1" mass="3"/>
      <body name="l" pos="0.15 0 0">
        <joint name="left_knee_pitch_joint" type="hinge" axis="0 1 0" damping="0.1"/>
        <geom type="capsule" fromto="0 0 0 0 0 -0.3" size="0.02" mass="0.5"/>
      </body>
      <body name="r" pos="-0.15 0 0">
        <joint name="right_knee_pitch_joint" type="hinge" axis="0 1 0" damping="0.1"/>
        <geom type="capsule" fromto="0 0 0 0 0 -0.3" size="0.02" mass="0.5"/>
      </body>
    </body>
  </worldbody>
  <actuator>
    <motor name="left_knee_pitch_joint" joint="left_knee_pitch_joint" ctrlrange="-200 200"/>
    <motor name="right_knee_pitch_joint" joint="right_knee_pitch_joint" ctrlrange="-200 200"/>
  </actuator>
</mujoco>
"""


def test_freebase_multijoint_mapping_and_isolated_spoof(tmp_path):
    from mujoco_can_bridge import MujocoCanBridge
    model_path = tmp_path / "freebase2.xml"
    model_path.write_text(_FREEBASE_MJCF)
    bus = can.Bus(interface="virtual", channel="fb2", receive_own_messages=True)
    b = MujocoCanBridge(str(model_path), DBC, bus=bus)

    # both named joints wired, and the free base (7 qpos / 6 dof) shifted their addresses off zero
    names = {bind.name for bind in b.bindings}
    assert names == {"left_knee_pitch_joint", "right_knee_pitch_joint"}
    left = next(bind for bind in b.bindings if bind.name == "left_knee_pitch_joint")
    assert left.qadr >= 7 and left.vadr >= 6   # past the free joint

    attacker = can.Bus(interface="virtual", channel="fb2", receive_own_messages=False)
    cmd = b.db.get_message_by_name("left_knee_pitch_joint_MIT_CMD")
    frame = can.Message(arbitration_id=cmd.frame_id, is_extended_id=False,
                        data=cmd.encode({"left_knee_pitch_joint_MIT_P_DES": 1.2,
                                         "left_knee_pitch_joint_MIT_V_DES": 0.0,
                                         "left_knee_pitch_joint_MIT_KP": 120.0,
                                         "left_knee_pitch_joint_MIT_KD": 3.0,
                                         "left_knee_pitch_joint_MIT_T_FF": 0.0}))
    right = next(bind for bind in b.bindings if bind.name == "right_knee_pitch_joint")
    l0, r0 = float(b.data.qpos[left.qadr]), float(b.data.qpos[right.qadr])
    for _ in range(400):
        attacker.send(frame)
        b.tick()
    lmoved, rmoved = float(b.data.qpos[left.qadr]), float(b.data.qpos[right.qadr])

    # spoofed joint tracks its setpoint; the un-commanded joint only drifts via free-base recoil,
    # so it moves, but far less than the directly-driven one.
    assert lmoved > 0.6, f"spoofed joint did not track positive setpoint: {l0} -> {lmoved}"
    assert abs(lmoved - l0) > 2 * abs(rmoved - r0), (
        f"spoofed joint should move much more than the un-spoofed one: "
        f"left {l0}->{lmoved}, right {r0}->{rmoved}")
    attacker.shutdown()
    b.bus.shutdown()


def _mit_frame(db, name, p_des, kp=80.0, kd=2.0):
    m = db.get_message_by_name(f"{name}_MIT_CMD")
    return can.Message(arbitration_id=m.frame_id, is_extended_id=False,
                       data=m.encode({f"{name}_MIT_P_DES": p_des, f"{name}_MIT_V_DES": 0.0,
                                      f"{name}_MIT_KP": kp, f"{name}_MIT_KD": kd, f"{name}_MIT_T_FF": 0.0}))


def test_dos_flood_starves_control_and_joint_goes_limp():
    """The DoS story: a 0x000 flood above bus capacity wins arbitration, starves the operator's
    command frames, and the comms watchdog faults the joint to safe-torque-off."""
    from mujoco_can_bridge import MujocoCanBridge
    bus = can.Bus(interface="virtual", channel="dos", receive_own_messages=True)
    b = MujocoCanBridge(MODEL, DBC, bus=bus, rate=200.0, cmd_timeout=0.05, bus_model=True)
    n = b.joint.name
    flood = can.Message(arbitration_id=0x000, data=bytes(8), is_extended_id=False)

    # phase 1 — operator alone: the joint tracks the commanded setpoint, not starved.
    for _ in range(300):
        bus.send(_mit_frame(b.db, n, 1.0))
        b.tick()
    assert float(b.data.qpos[0]) > 0.5, "joint should track the operator setpoint with no flood"
    assert not b.bindings[0].starved

    # phase 2 — operator keeps commanding, attacker floods id 0x000 well above the per-tick budget.
    for _ in range(300):
        bus.send(_mit_frame(b.db, n, 1.0))
        for _ in range(100):                       # 100 junk frames/tick >> rx_capacity (~39 @ 1Mbit/200Hz)
            bus.send(flood)
        b.tick()
    assert b.rx_capacity < 100, "test assumes the flood exceeds the modeled bus capacity"
    assert b.bindings[0].starved, "the flood should starve the joint past the comms watchdog"
    assert float(b.data.ctrl[0]) == 0.0, "a starved joint must be at safe-torque-off (limp)"
    bus.shutdown()


def test_bus_model_off_lets_control_survive_a_flood():
    """Control case: with the bitrate/arbitration model disabled, the plant processes every frame,
    so the same flood does NOT starve control — proving the model is what makes DoS bite."""
    from mujoco_can_bridge import MujocoCanBridge
    bus = can.Bus(interface="virtual", channel="dos_off", receive_own_messages=True)
    b = MujocoCanBridge(MODEL, DBC, bus=bus, rate=200.0, cmd_timeout=0.05, bus_model=False)
    n = b.joint.name
    flood = can.Message(arbitration_id=0x000, data=bytes(8), is_extended_id=False)
    for _ in range(300):
        bus.send(_mit_frame(b.db, n, 1.0))
        for _ in range(100):
            bus.send(flood)
        b.tick()
    assert not b.bindings[0].starved, "without the bus model a flood can't starve the operator"
    assert float(b.data.qpos[0]) > 0.5, "joint should still track the setpoint when the model is off"
    bus.shutdown()
