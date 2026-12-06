"""Milestone 0 sanity check: are the simulators installed and working?

Run:  python scripts/check_setup.py
It does not open any windows. For the visual check, also run
`python -m mujoco.viewer` and `opentrons_simulate --help` (see README).
"""

import shutil
import subprocess
import sys

print(f"Python      {sys.version.split()[0]}  ({sys.executable})")
if sys.version_info[:2] not in {(3, 10), (3, 11)}:
    print("  WARNING: the plan expects Python 3.10 or 3.11")

import pydantic
import pytest
import yaml  # noqa: F401

print(f"pydantic    {pydantic.VERSION}")
print(f"pytest      {pytest.__version__}")

import mujoco
import mujoco.viewer  # noqa: F401  (the GUI module; importing it proves it is present)

# Drop a ball from 1 m and let MuJoCo simulate 0.2 s of falling.
model = mujoco.MjModel.from_xml_string(
    """
    <mujoco>
      <worldbody>
        <body pos="0 0 1"><freejoint/><geom type="sphere" size="0.05"/></body>
      </worldbody>
    </mujoco>
    """
)
data = mujoco.MjData(model)
while data.time < 0.2:
    mujoco.mj_step(model, data)
print(f"mujoco      {mujoco.__version__}  (ball fell from 1.000 m to {data.qpos[2]:.3f} m: physics works)")

import opentrons

print(f"opentrons   {opentrons.__version__}")
exe = shutil.which("opentrons_simulate")
if exe is None:
    print("  ERROR: opentrons_simulate not on PATH - is the virtual environment activated?")
    sys.exit(1)
proc = subprocess.run([exe, "--help"], capture_output=True, text=True)
print(f"opentrons_simulate --help -> exit code {proc.returncode}")
sys.exit(proc.returncode)
