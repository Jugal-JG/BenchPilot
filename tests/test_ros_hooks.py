"""Milestone 7: the two small hooks the ROS 2 version needs in the core code.
These tests need no ROS 2 and run on Windows too."""

import sys

import pytest

from benchpilot.drivers import SimOT2, make_fake_drivers
from benchpilot.drivers.ot2_sim import OT2_PYTHON_ENV, ot2_python
from benchpilot.orchestrator import Orchestrator, RunState
from benchpilot.runlog import RunLogger

from conftest import read_log


def test_every_log_record_goes_to_the_listener_in_order(plan, tmp_path):
    seen = []
    result = Orchestrator(plan, make_fake_drivers(time_scale=0.01), runs_dir=tmp_path, on_event=seen.append).run()
    assert result.state == RunState.DONE
    assert seen == read_log(result.log_path)


def test_a_listener_that_raises_never_breaks_the_log(tmp_path):
    def broken(_record):
        raise RuntimeError("listener is down")

    log = RunLogger(tmp_path, "r1", listeners=[broken])
    log.event("run_started", state="IDLE")
    log.event("run_done", state="DONE")
    log.close()
    assert [r["event"] for r in read_log(tmp_path / "r1.jsonl")] == ["run_started", "run_done"]


def test_ot2_python_defaults_to_this_python(monkeypatch):
    monkeypatch.delenv(OT2_PYTHON_ENV, raising=False)
    assert ot2_python() == sys.executable
    monkeypatch.setenv(OT2_PYTHON_ENV, "/some/python3.11")
    assert ot2_python() == "/some/python3.11"
    assert ot2_python("/explicit/python") == "/explicit/python", "an explicit choice beats the environment"
    assert SimOT2(python="/explicit/python").python == "/explicit/python"


def test_ot2_sim_with_a_python_that_cant_start_fails_connect(tmp_path):
    ot2 = SimOT2(python=str(tmp_path / "no-such-python"))
    with pytest.raises(ConnectionError, match="can't start"):
        ot2.connect()


def test_ot2_sim_with_a_python_without_opentrons_fails_connect(monkeypatch):
    import subprocess
    from types import SimpleNamespace

    calls = []

    def fake_run(cmd, **kw):
        calls.append(cmd)
        return SimpleNamespace(returncode=1)  # "find_spec('opentrons') is None" in that Python

    monkeypatch.setattr(subprocess, "run", fake_run)
    ot2 = SimOT2(python="/other/python3.11")
    with pytest.raises(ConnectionError, match="not installed in /other/python3.11"):
        ot2.connect()
    assert calls and calls[0][:2] == ["/other/python3.11", "-I"]
