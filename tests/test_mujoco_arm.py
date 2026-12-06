"""Milestone 5: the MuJoCo arm as a driver. Every number checked here is a SIMULATION number.

"Done when": the full plan runs end to end in simulation (MuJoCo arm + Opentrons
simulator + mock reader). Also: the zone lock, the grasp check, the two sims agreeing
on where the plate is, milestone-2 faults ending in safe stops in the physics, and
the wells tinted by volume.
"""

import threading
import time
from pathlib import Path

import pytest

from benchpilot.chaos import run_chaos
from benchpilot.drivers import Command, FakeArm, FakeOT2, SimOT2, make_drivers
from benchpilot.drivers import world as W
from benchpilot.drivers.mujoco_arm import MujocoArm
from benchpilot.faults import Fault, FaultKind, predict_outcome
from benchpilot.orchestrator import FailureCategory, Orchestrator, RunState
from benchpilot.sim import bench as bench_mod
from benchpilot.sim.bench import Bench

from conftest import events

ROOT = Path(__file__).resolve().parents[1]
T = FaultKind
ARM_STEPS = ["arm_hotel_to_ot2", "arm_ot2_to_reader", "arm_reader_to_hotel"]


def run_mj(plan, tmp_path, *faults, ot2="fake", timeout_s=5.0, abort_timeout_s=0.5):
    """Run the plan with the MuJoCo arm (and, by default, the instant stand-in OT-2)."""
    plan = plan.with_timing(timeout_s=timeout_s, retry_delay_s=0.0)
    drivers = make_drivers(ot2=ot2, arm="mujoco", base_dir=ROOT, time_scale=0, faults=list(faults))
    drivers["arm"].build()  # build the physics before the clock starts (slow computers: ~1 s)
    result = Orchestrator(plan, drivers, runs_dir=tmp_path, abort_timeout_s=abort_timeout_s).run()
    return result, drivers


def move(arm, step_id, src, dst):
    return arm.execute(Command(step_id=step_id, action="move_plate",
                               params={"source": src, "destination": dst}), 30)


@pytest.fixture
def arm():
    a = MujocoArm("arm", world=W.FakeWorld())
    a.connect()
    return a


# --- "Done when": the full plan, end to end, in simulation ---------------------------------


@pytest.mark.sim
def test_full_plan_runs_end_to_end_in_simulation(plan, tmp_path):
    result, drivers = run_mj(plan, tmp_path, ot2="sim", timeout_s=30)
    arm = drivers["arm"]
    bench = arm.bench

    assert result.state == RunState.DONE
    assert result.qc_passed is True
    assert isinstance(drivers["ot2"], SimOT2)  # Opentrons' own simulator ran the protocol
    # both sims agree where the plate ended up: back in the hotel
    assert arm.world.plate_location == bench.plate_location() == W.HOTEL
    assert [(m["plate_from"], m["plate_at"]) for m in arm.moves] == [
        (W.HOTEL, W.OT2_SLOT_1), (W.OT2_SLOT_1, W.READER_TRAY), (W.READER_TRAY, W.HOTEL)]
    for m in arm.moves:
        assert m["placement"]["dist_mm"] < 1.0  # simulation bound, as in milestone 4
    assert bench.report.arm_hits == {} and bench.report.plate_hits == {}
    # zone lock: the arm did go into the OT-2's space, but only while holding the lock
    assert bench.report.zone_steps_inside > 0
    assert bench.report.zone_violations == 0
    assert arm.world.zone.holder is None
    # the plate visibly filled: every well tinted for 100 uL
    assert all(bench.well_fill(w) == pytest.approx(100 / bench_mod.TINT_FULL_UL, abs=1e-6) for w in W.WELLS_96)
    # the log carries the physics' own numbers for each move
    ok = {e["step_id"]: e for e in events(result.log_path, "step_ok")}
    assert ok["arm_hotel_to_ot2"]["data"]["numbers"] == "simulation (MuJoCo physics)"
    assert ok["arm_hotel_to_ot2"]["data"]["placement"]["nest"] == W.OT2_SLOT_1


def test_fake_arm_still_selectable(plan, tmp_path):
    drivers = make_drivers(ot2="fake", arm="fake", time_scale=0)
    assert isinstance(drivers["arm"], FakeArm)
    result = Orchestrator(plan.with_timing(retry_delay_s=0.0), drivers, runs_dir=tmp_path).run()
    assert result.state == RunState.DONE
    with pytest.raises(ValueError):
        make_drivers(arm="robot")


# --- milestone-2 faults, now in the physics ------------------------------------------------


@pytest.mark.parametrize("step", ARM_STEPS)
def test_dropped_plate_falls_in_the_physics(plan, tmp_path, step):
    result, drivers = run_mj(plan, tmp_path, Fault(step, T.DROP_PLATE))
    arm = drivers["arm"]

    assert result.failure_category == FailureCategory.PLATE_DROPPED
    assert arm.bench.plate_location() == W.FLOOR  # it really fell, in the physics
    assert arm.world.plate_location == W.FLOOR  # and the orchestrator's record says the same
    assert not arm.holding_plate
    assert arm.executions[step] == 1  # never re-tried
    # the arm stopped mid-swing; if any part of it is still inside the OT-2, it keeps the zone
    assert (arm.world.zone.holder == "arm") == arm.bench.arm_in_zone()


def test_hang_freezes_the_arm_holding_the_plate(plan, tmp_path):
    t0 = time.monotonic()
    result, drivers = run_mj(plan, tmp_path, Fault("arm_ot2_to_reader", T.HANG), timeout_s=2.0)
    arm = drivers["arm"]

    assert time.monotonic() - t0 < 15  # the run did not hang
    assert result.failure_category == FailureCategory.TIMEOUT
    after = {e["machine"]: e for e in events(result.log_path, "status_after_abort")}
    assert after["arm"]["machine_state"] == "ABORTED"
    assert after["arm"]["holding_plate"] is True  # stopped mid-carry, plate still in hand
    assert arm.world.plate_location == arm.bench.plate_location() == W.GRIPPER
    frozen_at = arm.bench.d.time
    time.sleep(0.3)
    assert arm.bench.d.time == frozen_at  # nothing is driving the arm any more


def test_disconnect_mid_carry(plan, tmp_path):
    result, drivers = run_mj(plan, tmp_path, Fault("arm_hotel_to_ot2", T.DISCONNECT))
    assert result.failure_category == FailureCategory.DISCONNECTED
    assert [e["machine"] for e in events(result.log_path, "abort_error")] == ["arm"]
    assert drivers["arm"].holding_plate  # lost contact while carrying


@pytest.mark.parametrize("kind", [T.ERROR, T.TRANSIENT])
def test_reported_errors_stop_before_moving(plan, tmp_path, kind):
    result, drivers = run_mj(plan, tmp_path, Fault("arm_ot2_to_reader", kind))
    assert result.failure_category == FailureCategory.DRIVER_ERROR  # arm moves are never retried
    assert drivers["arm"].executions["arm_ot2_to_reader"] == 1
    assert drivers["arm"].bench.plate_location() == W.OT2_SLOT_1  # the plate did not move


@pytest.mark.parametrize("fault", [Fault("arm", T.CONNECT_FAIL), Fault("arm", T.STATUS_GLITCH, 3)])
def test_machine_faults_fail_preflight(plan, tmp_path, fault):
    result, drivers = run_mj(plan, tmp_path, fault)
    assert result.failure_category == FailureCategory.PREFLIGHT_FAILED
    assert sum(drivers["arm"].executions.values()) == 0


def test_stuck_abort_cannot_freeze_the_safe_stop(plan, tmp_path):
    t0 = time.monotonic()
    result, _ = run_mj(plan, tmp_path, Fault("arm_hotel_to_ot2", T.HANG), Fault("arm", T.ABORT_HANG),
                       timeout_s=2.0, abort_timeout_s=0.3)
    assert result.failure_category == FailureCategory.TIMEOUT
    assert [e["machine"] for e in events(result.log_path, "abort_timeout")] == ["arm"]
    assert time.monotonic() - t0 < 15


def test_chaos_with_the_mujoco_arm(plan, tmp_path):
    """Random faults, the MuJoCo arm: every run ends as the safety rules predict."""
    report = run_chaos(plan, runs=12, seed=134, rate=0.3, step_timeout_s=2.0, abort_timeout_s=0.3,
                       runs_dir=tmp_path, arm="mujoco")
    assert [r.problems for r in report.bad_runs] == []
    # seeds 134-145 were picked because they cover every outcome, with only a couple of slow hangs
    assert set(report.outcomes) == {"DONE", "PLATE_DROPPED", "TIMEOUT", "DISCONNECTED",
                                    "DRIVER_ERROR", "PREFLIGHT_FAILED"}


# --- zone lock ----------------------------------------------------------------------------------


def test_arm_will_not_reach_in_while_the_ot2_holds_the_zone(arm):
    assert arm.world.zone.acquire("ot2")  # the OT-2 is running its protocol
    t0 = arm.bench.d.time
    r = move(arm, "m1", W.HOTEL, W.OT2_SLOT_1)
    assert not r.ok and r.error_code == "ZONE_LOCKED"
    assert arm.bench.d.time == t0  # refused before anything moved
    assert arm.bench.plate_location() == W.HOTEL
    assert arm.bench.report.zone_violations == 0


def test_ot2_protocol_run_holds_the_zone_against_the_arm(arm):
    """Run a (stand-in) protocol in the background; while it runs, the arm is refused."""
    assert move(arm, "m1", W.HOTEL, W.OT2_SLOT_1).ok
    assert arm.world.zone.holder is None  # the arm stepped back out after placing
    assert not arm.bench.arm_in_zone()

    ot2 = FakeOT2("ot2", time_scale=0.5, world=arm.world)  # its protocol takes 1 s
    ot2.connect()
    box = {}
    t = threading.Thread(target=lambda: box.setdefault("r", ot2.execute(
        Command(step_id="p", action="run_protocol", params={"protocol": "x"}), 5)))
    t.start()
    deadline = time.monotonic() + 2
    while arm.world.zone.holder != "ot2" and time.monotonic() < deadline:
        time.sleep(0.005)
    assert arm.world.zone.holder == "ot2"
    arm.world.reader_tray_open = True
    refused = move(arm, "m2", W.OT2_SLOT_1, W.READER_TRAY)
    t.join()
    assert box["r"].ok
    assert refused.error_code == "ZONE_LOCKED"
    assert arm.world.zone.holder is None  # released when the protocol finished
    assert move(arm, "m3", W.OT2_SLOT_1, W.READER_TRAY).ok  # now it may go
    assert arm.bench.report.zone_violations == 0


def test_ot2_will_not_start_while_the_arm_holds_the_zone(tmp_path):
    world = W.FakeWorld(plate_location=W.OT2_SLOT_1)
    assert world.zone.acquire("arm")
    cmd = Command(step_id="p", action="run_protocol", params={"protocol": "protocols/water_transfer.py"})
    for ot2 in (FakeOT2("ot2", time_scale=0, world=world), SimOT2("ot2", world=world, base_dir=ROOT)):
        ot2.connect()
        r = ot2.execute(cmd, 5)
        assert r.error_code == "ZONE_LOCKED"
    assert world.plate.volumes_ul == {}  # nothing was pipetted
    assert world.zone.holder == "arm"


def test_fake_arm_respects_the_zone_too():
    world = W.FakeWorld()
    world.zone.acquire("ot2")
    a = FakeArm("arm", time_scale=0, world=world)
    a.connect()
    assert move(a, "m1", W.HOTEL, W.OT2_SLOT_1).error_code == "ZONE_LOCKED"
    assert world.plate_location == W.HOTEL


def test_zone_watch_would_catch_an_arm_reaching_in_without_the_lock():
    """So "0 violations" in the end-to-end test means something."""
    b = Bench(start="park", zone_holder=lambda: None, zone_owner="arm")
    b.move_plate(W.HOTEL, W.OT2_SLOT_1)
    assert b.report.zone_violations > 0


def test_every_plan_move_passes_through_the_ot2_zone(arm):
    """A layout fact the zone lock relies on: even reader -> hotel swings past the OT-2's open
    front, so the arm takes the zone for it too (not only for moves to or from slot 1)."""
    b = arm.bench
    for src, dst in [(W.HOTEL, W.OT2_SLOT_1), (W.OT2_SLOT_1, W.READER_TRAY), (W.READER_TRAY, W.HOTEL)]:
        assert b.path_enters_zone(b.move_path(src, dst)), (src, dst)
    assert not b.path_enters_zone([b.pose(W.HOTEL, "tuck"), b.pose(W.HOTEL, "grasp")])


# --- grasp check, location agreement, preflight ----------------------------------------------


def test_failed_grasp_check_stops_without_lifting(plan, tmp_path, monkeypatch):
    monkeypatch.setattr(bench_mod, "GRASP_TOL_XY", 1e-6)  # an impossibly strict check: it must fail
    result, drivers = run_mj(plan, tmp_path)
    arm = drivers["arm"]
    assert result.failure_category == FailureCategory.DRIVER_ERROR
    assert result.failed_step == "arm_hotel_to_ot2"
    assert "grasp check failed" in result.message
    failed = events(result.log_path, "step_failed")[-1]
    assert failed["error_code"] == "GRASP_FAILED"
    assert not arm.holding_plate  # the plate was never locked to the gripper
    assert arm.bench.plate_location() == arm.world.plate_location == W.HOTEL


def test_preflight_fails_when_the_sims_disagree_about_the_plate(plan, tmp_path):
    plan = plan.with_timing(timeout_s=5, retry_delay_s=0.0)
    drivers = make_drivers(ot2="fake", arm="mujoco", time_scale=0)
    drivers["arm"].world.plate_location = W.READER_TRAY  # the record says reader; the physics says hotel
    result = Orchestrator(plan, drivers, runs_dir=tmp_path).run()
    assert result.failure_category == FailureCategory.PREFLIGHT_FAILED
    assert "MuJoCo bench has it at hotel" in result.message
    assert sum(drivers["arm"].executions.values()) == 0


def test_move_refused_when_record_and_physics_disagree(arm):
    arm.world.plate_location = W.OT2_SLOT_1  # wrong: the physics has it in the hotel
    t0 = arm.bench.d.time
    r = move(arm, "m1", W.OT2_SLOT_1, W.HOTEL)
    assert r.error_code == "LOCATION_MISMATCH"
    assert arm.bench.d.time == t0
    # the arm puts the physics' answer back into the record
    assert arm.world.plate_location == W.HOTEL


def test_move_refused_when_the_plate_is_not_at_the_source(arm):
    # the record and the physics agree (hotel), but the step asks for a plate from the reader
    arm.world.reader_tray_open = True
    t0 = arm.bench.d.time
    r = move(arm, "m1", W.READER_TRAY, W.HOTEL)
    assert r.error_code == "PLATE_NOT_AT_SOURCE"
    assert arm.bench.d.time == t0  # refused before the arm moved
    assert arm.world.plate_location == W.HOTEL


def test_move_refused_while_the_reader_tray_is_closed(arm):
    assert arm.world.reader_tray_open is False
    t0 = arm.bench.d.time
    r = move(arm, "m1", W.HOTEL, W.READER_TRAY)
    assert r.error_code == "TRAY_CLOSED"
    assert arm.bench.d.time == t0
    assert arm.world.plate_location == W.HOTEL


def test_preflight_rejects_a_place_the_arm_does_not_know(plan, tmp_path):
    steps = [s.model_copy(update={"params": {**s.params, "destination": "ot2_slot_2"}})
             if s.id == "arm_hotel_to_ot2" else s for s in plan.steps]
    result, drivers = run_mj(plan.model_copy(update={"steps": steps}), tmp_path)
    assert result.failure_category == FailureCategory.PREFLIGHT_FAILED
    assert "ot2_slot_2" in result.message
    assert sum(drivers["arm"].executions.values()) == 0


# --- abort, tint ----------------------------------------------------------------------------------


def test_abort_mid_move_freezes_the_arm(arm):
    box = {}
    t = threading.Thread(target=lambda: box.setdefault("r", move(arm, "m1", W.HOTEL, W.OT2_SLOT_1)))
    t.start()
    deadline = time.monotonic() + 10
    while arm.world.plate_location != W.GRIPPER and time.monotonic() < deadline:
        time.sleep(0.001)
    arm.abort()
    t.join(5)
    assert not t.is_alive()
    assert box["r"].error_code == "ABORTED"
    assert arm.status().state.value == "ABORTED"
    assert arm.holding_plate and arm.world.plate_location == W.GRIPPER


def test_wells_tint_by_the_volume_the_ot2_reports(arm):
    arm.world.plate.volumes_ul.update({"A1": 100.0, "B1": 80.0, "C1": 300.0})
    arm.world.notify("volumes")
    b = arm.bench
    assert b.well_fill("A1") == pytest.approx(100 / bench_mod.TINT_FULL_UL)
    assert b.well_fill("B1") == pytest.approx(80 / bench_mod.TINT_FULL_UL)
    assert b.well_fill("C1") == pytest.approx(1.0)  # capped at full colour
    assert b.well_fill("H12") == pytest.approx(0.0, abs=1e-6)  # empty stays grey (float32 colours)
    assert b.well_fill("B1") < b.well_fill("A1")  # less liquid, paler


def test_ot2_step_tints_the_plate_during_a_run(plan, tmp_path):
    steps = [s.model_copy(update={"params": {**s.params, "fake_volume_ul": 80}})
             if s.action == "run_protocol" else s for s in plan.steps]
    result, drivers = run_mj(plan.model_copy(update={"steps": steps}), tmp_path)
    assert result.state == RunState.DONE and result.qc_passed is False  # 80 uL: run fine, liquid wrong
    assert drivers["arm"].bench.well_fill("D7") == pytest.approx(80 / bench_mod.TINT_FULL_UL)


def test_fault_outcomes_match_the_independent_rules(plan, tmp_path):
    """The MuJoCo arm obeys the same safety rules as the fake one (faults.predict_outcome)."""
    for fault in [Fault("arm_reader_to_hotel", T.DROP_PLATE), Fault("arm_hotel_to_ot2", T.TRANSIENT)]:
        result, drivers = run_mj(plan, tmp_path, fault)
        predicted = predict_outcome(plan, [fault], {n: d.retry_safe_actions for n, d in drivers.items()})
        assert result.failure_category == predicted
