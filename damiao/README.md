# Damiao (DM) actuators on a virtual CAN bus

Runs the attack / IDS pipeline on synthetic Damiao MIT-mode traffic instead of the CARLA car.

| File | What |
|---|---|
| `damiao/protocol.py` | Model limits, **joint map (edit this)**, SDK-equivalent pack/unpack, system commands |
| `damiao/generate_dbc.py` | Writes `data/damiao.dbc` from the joint map |
| `data/damiao.dbc` | Generated DBC: per joint `_MIT_CMD`, `_POS_VEL`, `_VEL`, `_FB` |
| `damiao_vcan_up.sh` / `damiao_vcan_down.sh` | vcan0 + vcan1 attacker bridge (Linux only) |
| `damiao_traffic_generator.py` | Master + simulated joints; every MIT cmd gets one feedback frame |
| `tests/test_damiao_dbc.py` | Bit-layout + encode/decode round-trip tests |

## Quick start (Linux)
```bash
python3 -m damiao.generate_dbc            # after editing JOINTS
python3 -m pytest -q tests/test_damiao_dbc.py
./damiao_vcan_up.sh
python3 damiao_traffic_generator.py -d 60 &
python3 collect_traffic_logs.py -d 60 -f damiao_normal.log
python3 data/candump_csv_parser.py --input traffic_logs/damiao_normal.log
python3 data/can_bus_data_analyzer.py --input traffic_logs/damiao_normal_parsed.csv
```
No vcan (macOS): `python3 damiao_traffic_generator.py -d 60 --no-bus --log traffic_logs/damiao_normal.log`
writes the same candump format with synthesized timestamps.

## Protocol caveats
- Scaling depends on each motor's PMAX/VMAX/TMAX registers. Defaults from the vendor SDK are used;
  if your motors were reconfigured in DMTool, update `MODEL_LIMITS` and regenerate.
- System commands (enable/disable/zero/clear = `FF FF FF FF FF FF FF FC/FD/FE/FB`) share the MIT
  command ID, so the DBC decodes them as saturated MIT values. Use `parse_system_cmd()`.
- Not modeled: position-force mode (`0x300 + ID`, layout not in the public docs) and `0x7FF` register access.
- `can_network/dbc.py:load_and_validate` is CARLA-specific (requires THROTTLE, BRAKE, ...) and will reject
  this DBC. Load it with `cantools.database.load_file()` directly, as the generator does.
