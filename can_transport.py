"""
CAN transport factory — the one place the virtual-bus backend is chosen.

yes-carla-can hard-coded SocketCAN (`can.interface.Bus(channel="vcan0", interface="socketcan")`),
which only exists on Linux (vcan is a kernel module). This picks a backend that also works natively
on macOS, so the MuJoCo demo needs no Linux box:

  - "udp_multicast"  cross-process, same host, no kernel module. Works on macOS and Linux.
                     Separate processes (bridge, attacker, IDS) talk over a multicast group.  <-- default
  - "virtual"        in-process only (one Python process). Fastest; used by the tests.
  - "socketcan"      vcan0/vcan1 on Linux, for the candump/cangw-based datasets and the Linux demo.

Everything downstream already uses python-can's Bus, so switching backend is one call to open_bus().

Override without editing code:
    CAN_INTERFACE=socketcan CAN_CHANNEL=vcan0 python3 mujoco_can_bridge.py
    CAN_INTERFACE=virtual   python3 ...
    (udp_multicast: CAN_CHANNEL is a multicast IP, CAN_PORT a UDP port)
"""
import os

import can

DEFAULT_INTERFACE = "udp_multicast"

_ENV_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), ".can_env")


def _load_shared_env():
    """mujoco_up.sh writes .can_env (CAN_INTERFACE/CHANNEL/PORT) so every terminal shares one bus,
    the way yes-carla-can scripts all just find vcan0. Real env vars still win."""
    if not os.path.exists(_ENV_FILE):
        return
    with open(_ENV_FILE) as f:
        for line in f:
            line = line.strip()
            if not line or line.startswith("#"):
                continue
            key, _, val = line.partition("=")
            key, val = key.strip(), val.strip().strip('"').strip("'")
            if key and key not in os.environ:
                os.environ[key] = val


_load_shared_env()

_DEFAULT_CHANNEL = {
    "udp_multicast": "239.0.1.1",
    "socketcan": "vcan0",
    "virtual": "dm_demo",
}


def open_bus(interface=None, channel=None, receive_own_messages=False, **kwargs):
    """Open a python-can Bus using env defaults unless overridden.

    receive_own_messages=True lets one process both send and read its own frames — the bridge
    uses it so physics is driven by whatever is on the bus (legit *or* injected), the CARLA model.
    """
    interface = interface or os.environ.get("CAN_INTERFACE", DEFAULT_INTERFACE)
    channel = channel or os.environ.get("CAN_CHANNEL") or _DEFAULT_CHANNEL.get(interface, "dm_demo")

    opts = dict(interface=interface, channel=channel, receive_own_messages=receive_own_messages)
    if interface == "udp_multicast":
        opts["port"] = int(os.environ.get("CAN_PORT", "10000"))
    opts.update(kwargs)
    return can.Bus(**opts)
