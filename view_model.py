#!/usr/bin/env python3
"""Open a MuJoCo model in the passive viewer. On macOS run it with mjpython:

    mjpython view_model.py [models/T1_23dof.xml]

Uses launch_passive, which avoids the managed `python -m mujoco.viewer` path whose _Simulate GUI
can throw "RuntimeError: Caught an unknown exception!" on some macOS setups. Drag to orbit,
scroll to zoom, double-click a body to select. The robot has a floating base and no balance
controller, so it settles under gravity — expected.
"""
import sys
import time

import mujoco
import mujoco.viewer

path = sys.argv[1] if len(sys.argv) > 1 else "models/T1_23dof.xml"
model = mujoco.MjModel.from_xml_path(path)
data = mujoco.MjData(model)
print(f"loaded {path}: nq={model.nq} nv={model.nv} nu={model.nu}")

with mujoco.viewer.launch_passive(model, data) as viewer:
    while viewer.is_running():
        t = time.perf_counter()
        mujoco.mj_step(model, data)
        viewer.sync()
        dt = model.opt.timestep - (time.perf_counter() - t)
        if dt > 0:
            time.sleep(dt)
