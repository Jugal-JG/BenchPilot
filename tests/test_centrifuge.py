"""Milestone 11: the mock centrifuge and the plan that uses it (plans/water_spin_run.yaml).

The rules every driver follows are in test_driver_contract.py; these are the
centrifuge's own: it spins only lid closed, plate in, balanced; the arm can't reach
in while the lid is closed or the rotor turns; an abort leaves the lid locked until
the rotor stops; a spin is never repeated. Every number is a simulation number.
"""

from __future__ import annotations

import threading
import time
from pathlib import Path

import pytest

from benchpilot.chaos import run_chaos
from benchpilot.drivers import Command, FakeArm, make_fake_drivers
from benchpilot.drivers import world as W
from benchpilot.drivers.centrifuge import PLACE, MockCentrifuge, rcf_g
from benchpilot.faults import Fault, FaultInjector, FaultKind, FailureCategory
from benchpilot.orchestrator import Orchestrator, RunState
from benchpilot.plan import load_plan

from conftest import events

ROOT = Path(__file__).resolve().parents[1]
SPIN_PLAN = ROOT / "plans" / "water_spin_run.yaml"


def spin(**params) -> Command:
    return Command(step_id="spin", action="spin",
                   params={"rpm": 1000, "duration_s": 60, "counterbalance": True, **params})


def ready(plate_at: str = PLACE, time_scale: float = 0.01) -> tuple[MockCentrifuge, W.FakeWorld]:
    world = W.FakeWorld()
    world.plate_location = plate_at
    c = MockCentrifuge(world=world, time_scale=time_scale)
    c.connect()
    return c, world


@pytest.fixture
def spin_plan():
    return load_plan(SPIN_PLAN)


@pytest.mark.parametrize("params,why", [
    ({"rpm": 5000}, "rpm 5000 is outside 100-4000"),
    ({"rpm": 50}, "rpm 50 is outside"),
    ({"rpm": "fast"}, "rpm 'fast'"),
    ({"rpm": True}, "rpm True"),
    ({"duration_s": 0}, "duration_s 0 must be more than 0"),
    ({"duration_s": 7200}, "at most 3600"),
    ({"counterbalance": False}, "counterbalance must be true"),
    ({"speed": 3}, "unknown spin param(s) speed"),
])
def test_bad_spin_params_are_refused(params, why):
    c, _ = ready()
    r = c.validate(spin(**params))
    assert r.ok is False and r.error_code == "BAD_PARAMS" and why in r.message
    assert c.execute(spin(**params), 5).error_code == "BAD_PARAMS"  # and at run time too
    assert c.rpm == 0


def test_bad_spin_params_fail_preflight_before_anything_moves(spin_plan, tmp_path):
    raw = spin_plan.model_dump()
    for s in raw["steps"]:
        if s["id"] == "centrifuge_spin":
            s["params"]["counterbalance"] = False
    plan = type(spin_plan).model_validate(raw)
    drivers = make_fake_drivers(time_scale=0.0)
    result = Orchestrator(plan, drivers, runs_dir=tmp_path).run()
    assert result.state == RunState.FAILED and result.failure_category == FailureCategory.PREFLIGHT_FAILED
    assert "counterbalance must be true" in result.message
    assert sum(drivers["arm"].executions.values()) == 0
    assert drivers["arm"].world.plate_location == W.HOTEL


def test_spins_only_lid_closed_with_the_plate_in():
    c, world = ready()
    assert c.execute(Command(step_id="o", action="open_lid"), 5).ok
    r = c.execute(spin(), 5)
    assert r.error_code == "LID_OPEN" and c.rpm == 0
    c2, _ = ready(plate_at=W.HOTEL)
    r = c2.execute(spin(), 5)
    assert r.error_code == "NO_PLATE" and "hotel" in r.message


def test_spin_reports_simulated_time_and_g_force():
    c, _ = ready()
    r = c.execute(spin(rpm=1000, duration_s=60), 5)
    assert r.ok, r
    # 1000 rpm at 200 rpm/s: 5 s up, 60 s at speed, 5 s down; RCF = 1.118e-5 x 15 cm x 1000^2
    assert r.data["sim_seconds"] == 70.0 and r.data["rcf_g"] == 167.7 and r.data["simulated"] is True
    assert rcf_g(4000) == pytest.approx(2683.2)


def test_the_arm_cannot_reach_in_while_the_lid_is_closed():
    drivers = make_fake_drivers(time_scale=0.01)
    arm, cf = drivers["arm"], drivers["centrifuge"]
    for d in drivers.values():
        d.connect()
    arm.world.plate_location = W.OT2_SLOT_1
    move = Command(step_id="m", action="move_plate", params={"source": W.OT2_SLOT_1, "destination": PLACE})
    r = arm.execute(move, 5)
    assert r.ok is False and r.error_code == "PLACE_BLOCKED" and "lid is closed" in r.message
    assert arm.world.plate_location == W.OT2_SLOT_1 and arm.world.zone.holder is None  # nothing moved
    assert cf.execute(Command(step_id="o", action="open_lid"), 5).ok
    assert arm.execute(move, 5).ok and arm.world.plate_location == PLACE


def test_abort_mid_spin_keeps_the_lid_locked_until_the_rotor_stops():
    c, world = ready(time_scale=1.0)  # the spin takes 2 s, the coast 0.5 s
    arm = FakeArm("arm", world=world, time_scale=0.01)
    arm.connect()
    box = {}
    t = threading.Thread(target=lambda: box.setdefault("r", c.execute(spin(), 30)), daemon=True)
    t.start()
    while not c.rotor_turning():
        time.sleep(0.005)
    c.abort()
    t.join(1)
    assert box["r"].error_code == "ABORTED" and "coasting" in box["r"].message
    assert c.rotor_turning()
    c.connect()  # a new run's connect doesn't stop a rotor either
    r = c.execute(Command(step_id="o", action="open_lid"), 5)
    assert r.ok is False and r.error_code == "LID_LOCKED" and r.retryable is True
    out = Command(step_id="m", action="move_plate", params={"source": PLACE, "destination": W.HOTEL})
    assert arm.execute(out, 5).error_code == "PLACE_BLOCKED"
    time.sleep(0.55)
    assert not c.rotor_turning()
    assert c.execute(Command(step_id="o2", action="open_lid"), 5).ok
    assert arm.execute(out, 5).ok


def test_spin_plan_runs_done_with_stand_ins(spin_plan, tmp_path):
    drivers = make_fake_drivers(time_scale=0.0)
    result = Orchestrator(spin_plan, drivers, runs_dir=tmp_path).run()
    assert result.state == RunState.DONE, result.message
    assert result.qc_passed is True
    spun = next(e for e in events(result.log_path, "step_ok") if e["step_id"] == "centrifuge_spin")
    assert spun["data"]["sim_seconds"] == 70.0 and spun["data"]["rcf_g"] == 167.7
    assert drivers["arm"].world.plate_location == W.HOTEL


def test_a_spin_is_never_repeated_but_a_lid_is(spin_plan, tmp_path):
    plan = spin_plan.with_timing(retry_delay_s=0.0)
    lid = make_fake_drivers(time_scale=0.0, faults=[Fault("centrifuge_open_lid_after", FaultKind.TRANSIENT, 2)])
    assert Orchestrator(plan, lid, runs_dir=tmp_path).run().state == RunState.DONE
    assert lid["centrifuge"].executions["centrifuge_open_lid_after"] == 3

    drivers = make_fake_drivers(time_scale=0.0, faults=[Fault("centrifuge_spin", FaultKind.TRANSIENT)])
    result = Orchestrator(plan, drivers, runs_dir=tmp_path).run()
    assert result.failure_category == FailureCategory.DRIVER_ERROR and result.failed_step == "centrifuge_spin"
    assert drivers["centrifuge"].executions["centrifuge_spin"] == 1


def test_a_hung_spin_times_out_and_safe_stops(spin_plan, tmp_path):
    plan = spin_plan.with_timing(timeout_s=0.3, retry_delay_s=0.0)
    drivers = make_fake_drivers(time_scale=0.0, faults=[Fault("centrifuge_spin", FaultKind.HANG)])
    result = Orchestrator(plan, drivers, runs_dir=tmp_path).run()
    assert result.failure_category == FailureCategory.TIMEOUT and result.failed_step == "centrifuge_spin"
    assert drivers["centrifuge"].abort_calls >= 1
    assert drivers["arm"].world.plate_location == PLACE  # the plate stays in the rotor; nobody reaches in


def test_chaos_on_the_spin_plan(spin_plan, tmp_path):
    report = run_chaos(spin_plan, runs=150, seed=7000, rate=0.15, runs_dir=tmp_path)
    bad = report.bad_runs
    assert not bad, "\n".join(f"seed {r.seed}: {r.problems} faults={list(map(str, r.faults))}" for r in bad[:10])
    assert report.outcomes["DONE"] > 0 and report.outcomes["TIMEOUT"] > 0


def test_mujoco_arm_refuses_the_spin_plan_in_preflight(spin_plan, tmp_path):
    """The MuJoCo bench has no centrifuge yet: the plan is refused before anything moves."""
    pytest.importorskip("mujoco")
    from benchpilot.drivers.mujoco_arm import MujocoArm

    drivers = make_fake_drivers(time_scale=0.0)
    drivers["arm"] = MujocoArm("arm", world=drivers["ot2"].world)
    result = Orchestrator(spin_plan, drivers, runs_dir=tmp_path).run()
    assert result.failure_category == FailureCategory.PREFLIGHT_FAILED
    assert "'centrifuge' is not a place the arm knows" in result.message


@pytest.mark.sim
def test_spin_plan_done_with_opentrons_simulator(spin_plan, tmp_path):
    pytest.importorskip("opentrons")
    from benchpilot.drivers import make_drivers

    drivers = make_drivers(ot2="sim", arm="fake", base_dir=ROOT, time_scale=0.0)
    result = Orchestrator(spin_plan, drivers, runs_dir=tmp_path).run()
    assert result.state == RunState.DONE and result.qc_passed is True, result.message
