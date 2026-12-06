import json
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
