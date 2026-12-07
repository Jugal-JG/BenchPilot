"""Milestone 12: the plate is carried by friction (no weld), and the grasp check catches a slip.

Every number here is a simulation number (MuJoCo physics, soft contacts, one assumed
friction coefficient), not a measurement of a real gripper.
"""

from __future__ import annotations

from pathlib import Path

import mujoco
import numpy as np
import pytest

from benchpilot.drivers import make_drivers
from benchpilot.drivers import world as W
from benchpilot.orchestrator import FailureCategory, Orchestrator, RunState
from benchpilot.sim import kinematics as K
from benchpilot.sim import layout as L
from benchpilot.sim import scene as S
from benchpilot.sim.bench import SLIP_TOL, Bench, BenchError

from conftest import events

ROOT = Path(__file__).resolve().parents[1]
G = 9.81


def plate_contacts(bench: Bench) -> dict[str, np.ndarray]:
    """Per part touching the plate: the force it puts on the plate (world x, y, z) and the sum
    of the normal forces."""
    m, d = bench.m, bench.d
    out: dict[str, np.ndarray] = {}
    f = np.zeros(6)
    for i in range(d.ncon):
        c = d.contact[i]
        b1, b2 = m.geom_bodyid[c.geom1], m.geom_bodyid[c.geom2]
        if bench.plate_body not in (b1, b2):
            continue
        mujoco.mj_contactForce(m, d, i, f)
        world = c.frame.reshape(3, 3).T @ f[:3]  # force on geom2, in world axes
        if b1 == bench.plate_body:
            world = -world
        other = c.geom2 if b1 == bench.plate_body else c.geom1
        name = m.geom(other).name or m.body(m.geom_bodyid[other]).name
        acc = out.setdefault(name, np.zeros(4))
        acc[:3] += world
        acc[3] += f[0]
    return out


def test_there_is_no_weld_any_more():
    m = S.build_model()
    assert m.neq == 0  # no equality constraint of any kind: nothing locks the plate to the gripper
    assert m.geom("plate_body").priority >= 1  # the plate's friction decides its contacts
    assert m.actuator_forcerange[m.actuator("gripper").id].tolist() == [-S.GRIP_TORQUE, S.GRIP_TORQUE]


def test_only_the_pads_hold_the_plate_and_friction_carries_its_weight():
    """Lifted clear of the hotel: the two finger pads are the only parts touching the plate,
    squeezing it about equally from both sides, and the weight hangs on friction."""
    bench = Bench()
    bench.pick(W.HOTEL)
    held = plate_contacts(bench)
    assert set(held) == {"fixed_pad", "moving_pad"}, held
    fixed, moving = held["fixed_pad"], held["moving_pad"]
    assert 2.0 < fixed[3] < 10.0 and 2.0 < moving[3] < 10.0  # N, from GRIP_TORQUE (simulation)
    assert abs(fixed[3] - moving[3]) < 1.0  # the plate is pressed between them, not pushed aside
    weight = L.PLATE_MASS * G
    assert fixed[2] + moving[2] == pytest.approx(weight, rel=0.05)  # all of it from the pads
    # the least friction that could hold it: weight / (2 x squeeze); the default is far above it
    need = weight / (fixed[3] + moving[3])
    assert need < 0.1 and S.PLATE_FRICTION / need > 8
    assert bench.plate_location() == W.GRIPPER
    assert bench.grip_slip() < 0.0005


def test_coming_down_beside_the_plate_never_touches_it():
    """The pads reach down beside the plate: coming down and going back up (jaws open)
    keeps every arm part off a plate sitting in its nest."""
    assert K.check_approach(K.ArmKinematics(), K.load_poses()) > 0.0003


@pytest.mark.parametrize("friction", [0.15, S.PLATE_FRICTION])
def test_the_grip_holds_with_ordinary_friction(friction):
    bench = Bench(plate_friction=friction)
    p = bench.move_plate(W.HOTEL, W.OT2_SLOT_1)
    assert bench.plate_location() == W.OT2_SLOT_1
    assert p.dist_mm < 1.0 and abs(p.dz_mm) < 0.5
    assert bench.report.grip_slip_mm[W.HOTEL] < 1.0


def test_a_slippery_plate_slips_on_the_way_up_and_the_arm_stops():
    """Too little friction: the plate slides out of the jaws as the arm lifts. The grasp
    check sees it move in the jaws, stops the arm where it is and fails the move."""
    bench = Bench(plate_friction=0.03)
    above = np.array(bench.pose(W.HOTEL, "above"))
    with pytest.raises(BenchError) as err:
        bench.move_plate(W.HOTEL, W.OT2_SLOT_1)
    assert err.value.code == "PLATE_SLIPPED"
    assert "slipped" in str(err.value) and "came to rest at: hotel" in str(err.value)
    assert not bench.holding
    assert bench.plate_location() == W.HOTEL  # left behind, back in its nest
    # stopped on the way up, well short of the "above" pose, and holding still
    assert np.max(np.abs(bench.d.qpos[bench.qadr] - above)) > 0.05
    assert np.max(np.abs(bench.d.ctrl[bench.arm_act] - bench.d.qpos[bench.qadr])) < 0.002
    assert bench.report.placements == []


def test_friction_lost_mid_carry_is_caught_at_once():
    """The plate turns slippery halfway through a carry: it slips, the arm stops within a
    few physics steps (it moves no further), and the plate falls to the floor."""
    bench = Bench()
    bench.pick(W.HOTEL)
    bench.carry_partway(W.HOTEL, W.OT2_SLOT_1, 0.3)
    q_before = bench.d.qpos[bench.qadr].copy()
    bench.m.geom_friction[bench.plate_geom][0] = 0.02
    with pytest.raises(BenchError) as err:
        bench.carry_partway(W.HOTEL, W.OT2_SLOT_1, 0.9)
    assert err.value.code == "PLATE_SLIPPED"
    assert np.max(np.abs(bench.d.qpos[bench.qadr] - q_before)) < 0.01  # rad: it stopped where it was
    assert bench.plate_location() == W.FLOOR
    assert bench.report.grip_slip_mm[W.HOTEL] >= SLIP_TOL * 1000


def test_slip_check_is_not_tripped_by_ordinary_creep():
    """With low but holding friction, the plate creeps well under the slip limit over a whole cycle."""
    bench = Bench(plate_friction=0.15)
    report = bench.run_cycle()
    assert report.final_location == W.HOTEL
    assert max(report.grip_slip_mm.values()) < SLIP_TOL * 1000 / 2


def test_a_slippery_plate_safe_stops_the_run(plan, tmp_path):
    """The same through the orchestrator: the arm's first move fails with the plate left in
    the hotel, the run goes to a safe stop (every machine told to stop), nothing after runs."""
    drivers = make_drivers(ot2="fake", arm="mujoco", base_dir=ROOT, time_scale=0)
    arm = drivers["arm"]
    arm.build().m.geom_friction[arm.bench.plate_geom][0] = 0.03
    plan = plan.with_timing(timeout_s=10.0, retry_delay_s=0.0)
    result = Orchestrator(plan, drivers, runs_dir=tmp_path).run()

    assert result.state == RunState.FAILED
    assert result.failure_category == FailureCategory.PLATE_DROPPED
    assert result.failed_step == "arm_hotel_to_ot2"
    assert "slipped" in result.message
    failed = events(result.log_path, "step_failed")
    assert failed[0]["error_code"] == "PLATE_SLIPPED"
    states = [r["to_state"] for r in events(result.log_path, "state_changed")]
    assert states == ["PREFLIGHT", "RUNNING", "SAFE_STOP", "FAILED"]
    assert all(drivers[m].abort_calls == 1 for m in plan.machines if hasattr(drivers[m], "abort_calls"))
    assert arm.executions["arm_hotel_to_ot2"] == 1  # never retried
    assert sum(drivers["ot2"].executions.values()) == 0
    assert arm.world.plate_location == arm.bench.plate_location() == W.HOTEL
    assert not arm.holding_plate
