"""Milestone 1: the normal path, the state machine, and preflight."""

import pytest
from pydantic import ValidationError

from benchpilot.drivers import FakeArm, make_fake_drivers
from benchpilot.faults import Fault, FaultKind
from benchpilot.orchestrator import FailureCategory, IllegalTransition, Orchestrator, RunState
from benchpilot.plan import Plan

from conftest import events, read_log

FAST = 0.01  # fake machines run 100x faster in tests


def test_plan_has_seven_steps_starting_with_preflight(plan):
    assert len(plan.steps) == 7
    assert plan.steps[0].is_preflight
    assert plan.machines == {"arm", "ot2", "reader"}


def test_happy_path_reaches_done_and_writes_log(plan, tmp_path):
    drivers = make_fake_drivers(time_scale=FAST)
    result = Orchestrator(plan, drivers, runs_dir=tmp_path).run()

    assert result.state == RunState.DONE
    assert result.failure_category is None
    assert result.log_path == tmp_path / f"{result.run_id}.jsonl"

    records = read_log(result.log_path)
    for r in records:  # every line carries the required fields
        assert {"run_id", "step_id", "event", "duration_s"} <= r.keys()
        assert r["run_id"] == result.run_id
    assert [r["step_id"] for r in events(result.log_path, "step_ok")] == [s.id for s in plan.steps]
    assert [r["to_state"] for r in events(result.log_path, "state_changed")] == ["PREFLIGHT", "RUNNING", "DONE"]
    assert records[-1]["event"] == "run_done"

    assert len(result.step_results["reader_read"].data["absorbance"]) == 96
    assert result.qc_passed is True  # the fake OT-2 puts 100 uL everywhere, as the plan expects
    assert drivers["arm"].world.plate_location == "hotel"  # the plate made the round trip


def test_driver_exception_is_caught(fast_plan, tmp_path):
    class CrashingArm(FakeArm):
        def execute(self, cmd, timeout_s):
            raise RuntimeError("bug in driver code")

    drivers = make_fake_drivers(time_scale=0)
    drivers["arm"] = CrashingArm("arm", time_scale=0, world=drivers["ot2"].world)
    result = Orchestrator(fast_plan, drivers, runs_dir=tmp_path).run()

    assert result.failure_category == FailureCategory.DRIVER_EXCEPTION
    assert "bug in driver code" in result.message


def test_preflight_fails_if_a_machine_is_missing(fast_plan, tmp_path):
    drivers = make_fake_drivers(time_scale=0)
    del drivers["reader"]
    result = Orchestrator(fast_plan, drivers, runs_dir=tmp_path).run()

    assert result.failure_category == FailureCategory.PREFLIGHT_FAILED
    assert "reader" in result.message


def test_preflight_fails_if_a_machine_cannot_connect(fast_plan, tmp_path):
    drivers = make_fake_drivers(time_scale=0, faults=[Fault("ot2", FaultKind.CONNECT_FAIL)])
    result = Orchestrator(fast_plan, drivers, runs_dir=tmp_path).run()

    assert result.state == RunState.FAILED
    assert result.failure_category == FailureCategory.PREFLIGHT_FAILED
    # no machine moved: no step after preflight was started
    assert [r["step_id"] for r in events(result.log_path, "step_started")] == ["preflight"]


def test_illegal_state_transition_is_refused(plan, tmp_path):
    orch = Orchestrator(plan, make_fake_drivers(time_scale=0), runs_dir=tmp_path)
    with pytest.raises(IllegalTransition):
        orch._transition(RunState.DONE)  # IDLE cannot jump straight to DONE


def test_plan_must_start_with_preflight(plan):
    data = plan.model_dump()
    data["steps"] = data["steps"][1:]
    with pytest.raises(ValidationError):
        Plan.model_validate(data)
