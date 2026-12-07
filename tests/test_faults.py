"""Milestone 2: each kind of fault ends in the right safe stop, and only safe steps are retried."""

import time

import pytest

from benchpilot.drivers import FakePlateReader, make_fake_drivers
from benchpilot.faults import Fault, FaultKind, parse_fault, validate_faults
from benchpilot.orchestrator import FailureCategory, Orchestrator, RunState

from conftest import events

T = FaultKind


def run(plan, tmp_path, *faults, abort_timeout_s=0.3):
    drivers = make_fake_drivers(time_scale=0, faults=list(faults))
    result = Orchestrator(plan, drivers, runs_dir=tmp_path, abort_timeout_s=abort_timeout_s).run()
    return result, drivers


# --- the three headline faults: timeout, dropped plate, disconnect -------------


def test_hung_machine_times_out_and_aborts_everything(fast_plan, tmp_path):
    t0 = time.monotonic()
    result, drivers = run(fast_plan, tmp_path, Fault("arm_ot2_to_reader", T.HANG))

    assert time.monotonic() - t0 < 3  # the run did not hang
    assert result.state == RunState.FAILED
    assert result.failure_category == FailureCategory.TIMEOUT
    assert result.failed_step == "arm_ot2_to_reader"
    assert all(drivers[m].abort_calls == 1 for m in fast_plan.machines)  # every machine of the plan told to stop
    assert drivers["centrifuge"].abort_calls == 0  # a machine the plan doesn't use is left alone
    states = [r["to_state"] for r in events(result.log_path, "state_changed")]
    assert states == ["PREFLIGHT", "RUNNING", "SAFE_STOP", "FAILED"]


def test_dropped_plate(fast_plan, tmp_path):
    result, drivers = run(fast_plan, tmp_path, Fault("arm_hotel_to_ot2", T.DROP_PLATE))

    assert result.failure_category == FailureCategory.PLATE_DROPPED
    assert drivers["arm"].world.plate_location == "floor"
    assert drivers["arm"].executions["arm_hotel_to_ot2"] == 1  # never re-tried
    assert drivers["ot2"].executions["ot2_run_protocol"] == 0  # nothing ran after it


def test_disconnect_mid_step(fast_plan, tmp_path):
    result, drivers = run(fast_plan, tmp_path, Fault("ot2_run_protocol", T.DISCONNECT))

    assert result.failure_category == FailureCategory.DISCONNECTED
    # abort can't reach a disconnected machine: that is logged, and the run still ends
    errors = events(result.log_path, "abort_error")
    assert [e["machine"] for e in errors] == ["ot2"]
    after = {e["machine"]: e["machine_state"] for e in events(result.log_path, "status_after_abort")}
    assert after == {"arm": "ABORTED", "ot2": "DISCONNECTED", "reader": "ABORTED"}


def test_machine_error_stops_before_later_steps(fast_plan, tmp_path):
    result, drivers = run(fast_plan, tmp_path, Fault("ot2_run_protocol", T.ERROR))

    assert result.failure_category == FailureCategory.DRIVER_ERROR
    started = [r["step_id"] for r in events(result.log_path, "step_started")]
    assert "reader_open_tray" not in started


def test_arm_frozen_mid_carry_is_reported_holding_the_plate(fast_plan, tmp_path):
    result, drivers = run(fast_plan, tmp_path, Fault("arm_hotel_to_ot2", T.HANG))

    assert result.failure_category == FailureCategory.TIMEOUT
    assert drivers["arm"].world.plate_location == "gripper"
    arm_after = [e for e in events(result.log_path, "status_after_abort") if e["machine"] == "arm"][0]
    assert arm_after["machine_state"] == "ABORTED"
    assert arm_after["holding_plate"] is True  # the log tells the operator where the plate is


# --- retries --------------------------------------------------------------------


def test_read_glitch_is_retried_and_run_finishes(fast_plan, tmp_path):
    result, drivers = run(fast_plan, tmp_path, Fault("reader_read", T.TRANSIENT, times=2))

    assert result.state == RunState.DONE
    assert drivers["reader"].executions["reader_read"] == 3  # 2 glitches + 1 success
    assert len(events(result.log_path, "step_retry")) == 2
    assert events(result.log_path, "step_ok")[-2]["attempts"] == 3


def test_read_glitch_beyond_retry_limit_fails(fast_plan, tmp_path):
    result, drivers = run(fast_plan, tmp_path, Fault("reader_read", T.TRANSIENT, times=3))  # plan allows 2 retries

    assert result.failure_category == FailureCategory.DRIVER_ERROR
    assert drivers["reader"].executions["reader_read"] == 3
    assert "retry limit" in events(result.log_path, "retry_refused")[0]["reason"]


@pytest.mark.parametrize("step_id", ["arm_hotel_to_ot2", "arm_ot2_to_reader", "arm_reader_to_hotel", "ot2_run_protocol"])
def test_plate_moving_steps_are_never_retried(fast_plan, tmp_path, step_id):
    """Even if the machine says 'try again', a move (or a protocol run) is not repeated."""
    result, drivers = run(fast_plan, tmp_path, Fault(step_id, T.TRANSIENT))

    assert result.state == RunState.FAILED
    assert result.failure_category == FailureCategory.DRIVER_ERROR
    machine = step_id.split("_")[0]
    assert drivers[machine].executions[step_id] == 1
    assert "not a retry-safe action" in events(result.log_path, "retry_refused")[0]["reason"]


def test_retry_refused_while_holding_plate(fast_plan, tmp_path):
    """Second safety net: even a retry-safe action is not retried by a machine holding a plate."""

    class GrippingReader(FakePlateReader):
        # Pretend this reader grips the plate once a read has started.
        def status(self):
            s = super().status()
            return s.model_copy(update={"holding_plate": self.executions["reader_read"] > 0})

    drivers = make_fake_drivers(time_scale=0, faults=[Fault("reader_read", T.TRANSIENT)])
    old = drivers["reader"]
    drivers["reader"] = GrippingReader("reader", time_scale=0, faults=old.faults, world=old.world)
    result = Orchestrator(fast_plan, drivers, runs_dir=tmp_path).run()

    assert result.failure_category == FailureCategory.DRIVER_ERROR
    assert drivers["reader"].executions["reader_read"] == 1
    assert "holding a plate" in events(result.log_path, "retry_refused")[0]["reason"]


def test_retries_on_a_move_step_are_rejected_in_preflight(fast_plan, tmp_path):
    steps = [s.model_copy(update={"retries": 1}) if s.id == "arm_hotel_to_ot2" else s for s in fast_plan.steps]
    bad_plan = fast_plan.model_copy(update={"steps": steps})
    result, _ = run(bad_plan, tmp_path)

    assert result.failure_category == FailureCategory.PREFLIGHT_FAILED
    assert "not a retry-safe action" in result.message


def test_status_glitch_is_rechecked_in_preflight(fast_plan, tmp_path):
    result, _ = run(fast_plan, tmp_path, Fault("ot2", T.STATUS_GLITCH, times=2))  # plan allows 2 re-checks
    assert result.state == RunState.DONE
    assert len(events(result.log_path, "status_retry")) == 2

    result, _ = run(fast_plan, tmp_path, Fault("ot2", T.STATUS_GLITCH, times=3))
    assert result.failure_category == FailureCategory.PREFLIGHT_FAILED


def test_stuck_abort_does_not_hang_safe_stop(fast_plan, tmp_path):
    t0 = time.monotonic()
    result, drivers = run(fast_plan, tmp_path, Fault("ot2_run_protocol", T.ERROR), Fault("arm", T.ABORT_HANG))

    assert time.monotonic() - t0 < 3
    assert result.state == RunState.FAILED
    assert [e["machine"] for e in events(result.log_path, "abort_timeout")] == ["arm"]
    assert drivers["reader"].abort_calls == 1  # the other machines were still stopped


# --- fault parsing ---------------------------------------------------------------


def test_parse_fault():
    assert parse_fault("reader_read:transient:2") == Fault("reader_read", T.TRANSIENT, 2)
    assert parse_fault("arm:abort_hang") == Fault("arm", T.ABORT_HANG, 1)
    with pytest.raises(ValueError):
        parse_fault("reader_read:explode")


def test_validate_faults(plan):
    validate_faults(plan, [Fault("arm_hotel_to_ot2", T.DROP_PLATE), Fault("ot2", T.CONNECT_FAIL)])
    with pytest.raises(ValueError, match="drop_plate"):
        validate_faults(plan, [Fault("reader_read", T.DROP_PLATE)])
    with pytest.raises(ValueError, match="not a step id"):
        validate_faults(plan, [Fault("no_such_step", T.HANG)])
