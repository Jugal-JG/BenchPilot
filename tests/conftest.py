import json
import subprocess
from pathlib import Path

import pytest

from benchpilot.plan import load_plan

PLAN_PATH = Path(__file__).resolve().parents[1] / "plans" / "water_run.yaml"


@pytest.fixture
def plan():
    return load_plan(PLAN_PATH)


@pytest.fixture
def fast_plan(plan):
    """The real plan with short timeouts and no retry pauses, so failure tests take milliseconds."""
    return plan.with_timing(timeout_s=0.3, retry_delay_s=0.0)


def read_log(path):
    return [json.loads(line) for line in Path(path).read_text(encoding="utf-8").splitlines()]


def events(path, name):
    return [r for r in read_log(path) if r["event"] == name]


def need_ot2_sim():
    """Skip unless the Python that runs Opentrons' simulator has opentrons. That Python is
    $BENCHPILOT_OT2_PYTHON (in Ubuntu with ROS 2: .venv-ot2, set by ros2/env.sh) or this one,
    so these tests also run from .venv-ros, which has no opentrons of its own."""
    from benchpilot.drivers.ot2_sim import ot2_python

    py = ot2_python()
    if subprocess.run([py, "-I", "-c", "import opentrons"], capture_output=True).returncode != 0:
        pytest.skip(f"Opentrons' simulator is not available in {py} (set BENCHPILOT_OT2_PYTHON)")
