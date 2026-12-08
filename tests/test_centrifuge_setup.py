"""The "centrifuge" bench setup: a centrifuge in the MuJoCo physics (motor-driven rotor,
hinged lid, carrier), with the SO-101 on a rail to reach it. Every number is a SIMULATION
number; the liquid is not simulated.

Both setups stay selectable: the standard bench (hotel, OT-2, reader) must be exactly what
it was, and the centrifuge bench must keep every rule the standard one keeps (no part of the
arm in a bench part, the plate set down within a millimetre, the OT-2 zone lock) plus the
centrifuge's own (lid closed and plate in to spin, lid locked while the rotor turns, the lid
won't close on the arm, an abort leaves the rotor coasting down with the lid locked).
"""

import math
import time
from pathlib import Path

import pytest

from benchpilot.__main__ import main as cli
from benchpilot.drivers import Command, MockCentrifuge, make_drivers, setup_for
from benchpilot.drivers.mujoco_centrifuge import MujocoCentrifuge
from benchpilot.faults import Fault, FaultKind
from benchpilot.orchestrator import Orchestrator, RunState
from benchpilot.plan import load_plan
from benchpilot.sim import kinematics as K
from benchpilot.sim import layout as L
from benchpilot.sim.bench import Bench
from benchpilot.sim.scene import RAIL_JOINT, ROTOR_JOINT, build_model

ROOT = Path(__file__).resolve().parents[1]
SPIN_PLAN = ROOT / "plans" / "water_spin_run.yaml"


# --- both setups, side by side ---------------------------------------------------------------


def test_the_standard_bench_is_unchanged():
    """No rail, no centrifuge, and the poses it was taught before the centrifuge existed."""
    assert set(L.nests()) == {"hotel", "ot2_slot_1", "reader_tray"}
    m = build_model()
    names = {m.joint(i).name for i in range(m.njnt)}
    assert RAIL_JOINT not in names and ROTOR_JOINT not in names
    assert "rail" not in K.load_poses()["locations"]["hotel"]


def test_the_centrifuge_bench_adds_a_place_a_rail_and_a_rotor():
    assert set(L.nests("centrifuge")) == {"hotel", "ot2_slot_1", "reader_tray", "centrifuge"}
    m = build_model("centrifuge")
    names = {m.joint(i).name for i in range(m.njnt)}
    assert {RAIL_JOINT, ROTOR_JOINT, "centrifuge_lid"} <= names
    with pytest.raises(ValueError):
        L.check_setup("garage")


def test_the_centrifuge_bench_reuses_the_standard_poses():
    """Only the centrifuge was taught on the new bench: the old places keep their poses."""
    std, cf = K.load_poses(), K.load_poses(K.poses_file("centrifuge"))
    for name in ("hotel", "ot2_slot_1", "reader_tray"):
        assert cf["locations"][name] == std["locations"][name]
    assert K.location_rail(cf, "centrifuge") == pytest.approx(-L.RAIL_TRAVEL)
    assert K.location_rail(cf, "hotel") == 0.0


def test_auto_picks_the_bench_from_the_plan():
    assert setup_for(load_plan(SPIN_PLAN).machines) == "centrifuge"
    assert setup_for(load_plan(ROOT / "plans" / "water_run.yaml").machines) == "standard"
    assert setup_for({"arm", "centrifuge"}, "standard") == "standard"


def test_make_drivers_puts_the_centrifuge_in_the_physics_only_on_its_bench():
    std = make_drivers(ot2="fake", arm="mujoco", time_scale=0)
    assert type(std["centrifuge"]) is MockCentrifuge
    cf = make_drivers(ot2="fake", arm="mujoco", time_scale=0, setup="centrifuge")
    assert isinstance(cf["centrifuge"], MujocoCentrifuge) and cf["arm"].setup == "centrifuge"
    with pytest.raises(ValueError):
        MujocoCentrifuge(arm=std["arm"])  # the standard bench has no centrifuge to drive


def test_cli_refuses_the_centrifuge_bench_without_the_mujoco_arm(capsys):
    assert cli(["run", str(SPIN_PLAN), "--arm", "fake", "--setup", "centrifuge"]) == 2
    assert "needs the MuJoCo arm" in capsys.readouterr().err


# --- the model ---------------------------------------------------------------------------------


def test_centrifuge_bench_builds_and_nothing_overlaps_at_rest():
    from benchpilot.sim.clearance import overlaps

    bench = Bench(setup="centrifuge")
    m, d = bench.m, bench.d
    arm = m.geom_contype == 1
    deep = [i for i in range(d.ncon) if d.contact[i].dist < -0.0005 and (arm[d.contact[i].geom1] or arm[d.contact[i].geom2])]
    assert deep == []
    assert overlaps(m, d, bench.all_arm_geoms, bench.bench_geoms, tol=0.0005) == []


def test_every_centrifuge_bench_path_is_clear():
    kin = K.ArmKinematics(setup="centrifuge")
    poses = K.load_poses(K.poses_file("centrifuge"))
    assert K.check_paths(kin, poses, samples=31) == 31  # 8 moves x 4 places, less one: the rail is checked too
    assert K.check_approach(kin, poses, setup="centrifuge") > 0.0


# --- the cycle in physics ------------------------------------------------------------------------


@pytest.fixture(scope="module")
def cycle():
    bench = Bench(setup="centrifuge", check_clearance=True)
    stops: list[tuple[str, str]] = []
    report = bench.run_cycle(on_stop=lambda label: stops.append((label, bench.plate_location())),
                             spin_rpm=1000, spin_s=5)
    return bench, report, stops


@pytest.mark.sim
def test_cycle_goes_through_the_centrifuge(cycle):
    _, rep, stops = cycle
    assert [s[1] for s in stops] == ["hotel", "ot2_slot_1", "centrifuge", "centrifuge", "reader_tray", "hotel"]
    assert rep.final_location == "hotel"


@pytest.mark.sim
def test_the_rotor_reaches_its_speed_and_comes_back_to_load(cycle):
    _, rep, _ = cycle
    (spin,) = rep.spins
    assert spin["rpm_reached"] == pytest.approx(1000, abs=5)
    assert spin["rpm_min_at_speed"] > 990
    assert spin["seconds_at_speed"] == pytest.approx(5, abs=0.01)
    assert abs(spin["index_error_deg"]) < 0.5  # back at the loading angle, so the arm can pick up again
    assert not spin["aborted"]


@pytest.mark.sim
def test_nothing_hits_and_the_plate_lands_within_a_millimetre(cycle):
    _, rep, _ = cycle
    assert rep.arm_hits == {} and rep.plate_hits == {} and rep.landing_hits == {}
    assert rep.clearance_mm == {}  # no arm part in any bench part, centrifuge and lid included
    for p in rep.placements:
        assert p.dist_mm < 1.0, p
    assert max(rep.grip_slip_mm.values()) < 1.0


# --- the driver: the plan end to end, and the centrifuge's rules ----------------------------------


def spin_drivers(*faults):
    drivers = make_drivers(ot2="fake", arm="mujoco", time_scale=0, faults=list(faults), setup="centrifuge")
    drivers["arm"].build()
    return drivers


@pytest.mark.sim
def test_spin_plan_runs_done_with_the_physics_centrifuge(tmp_path):
    drivers = spin_drivers()
    result = Orchestrator(load_plan(SPIN_PLAN), drivers, runs_dir=tmp_path).run()
    assert result.state == RunState.DONE and result.qc_passed
    spun = result.step_results["centrifuge_spin"].data
    assert spun["rpm_reached"] == pytest.approx(1000, abs=5)
    assert spun["rcf_g"] == pytest.approx(83.8, abs=0.5)  # 1000 rpm on the 75 mm rotor
    assert spun["simulated"] and "liquid is not simulated" in spun["physics"]
    b = drivers["arm"].bench
    assert b.plate_location() == "hotel" and drivers["arm"].world.plate_location == "hotel"
    assert b.report.arm_hits == {} and b.report.zone_violations == 0
    moved = [mv["plate_at"] for mv in drivers["arm"].moves]
    assert moved == ["ot2_slot_1", "centrifuge", "reader_tray", "hotel"]


def load_into_centrifuge(drivers):
    arm, cf = drivers["arm"], drivers["centrifuge"]
    for d in drivers.values():
        d.connect()

    def ok(driver, action, **params):
        r = driver.execute(Command(step_id=action, action=action, params=params), 30)
        assert r.ok, r.message
        return r

    ok(arm, "move_plate", source="hotel", destination="ot2_slot_1")
    ok(cf, "open_lid")
    ok(arm, "move_plate", source="ot2_slot_1", destination="centrifuge")
    return arm, cf, ok


@pytest.mark.sim
def test_the_lid_will_not_close_on_the_arm():
    drivers = spin_drivers()
    arm, cf, ok = load_into_centrifuge(drivers)
    b = arm.bench
    b.travel_to("centrifuge")
    b.move_to(b.pose("centrifuge", "above"), rail=b.rail_of("centrifuge"))
    r = cf.execute(Command(step_id="close", action="close_lid"), 5)
    assert not r.ok and r.error_code == "ARM_IN_THE_WAY"
    assert b.lid_angle() < L.LID_OPEN / 2  # still open


@pytest.mark.sim
def test_abort_mid_spin_coasts_the_rotor_down_with_the_lid_locked(tmp_path):
    """The spin hangs (the controller stops answering), the step times out, the safe stop
    aborts the centrifuge: the motor is cut, the rotor runs down by itself, and the lid
    stays locked until it has stopped and is back at its loading angle."""
    plan = load_plan(SPIN_PLAN)
    raw = plan.model_dump()
    for s in raw["steps"]:
        if s["id"] == "centrifuge_spin":
            s["timeout_s"] = 2.0
    plan = type(plan).model_validate(raw)
    drivers = spin_drivers(Fault("centrifuge_spin", FaultKind.HANG))
    cf, b = drivers["centrifuge"], drivers["arm"].bench
    result = Orchestrator(plan, drivers, runs_dir=tmp_path, abort_timeout_s=2.0).run()
    assert result.state == RunState.FAILED and result.failed_step == "centrifuge_spin"
    assert cf.abort_calls >= 1
    # it was spinning when it was cut: the guard keeps the arm out and the lid shut meanwhile
    deadline = time.monotonic() + 60
    while cf._coasting.is_set() and time.monotonic() < deadline:
        assert cf.world.place_guards["centrifuge"]() is not None
        time.sleep(0.05)
    assert not cf._coasting.is_set(), "the rotor never came to a stop"
    assert not cf.rotor_turning()
    assert abs(math.degrees(b.rotor_angle() - b.rotor_target)) < 0.5
    assert b.plate_location() == "centrifuge"  # the plate rode it out in its carrier
    n, p = b.nest_now("centrifuge"), b.d.xpos[b.plate_body]
    assert math.hypot(p[0] - n.x, p[1] - n.y) < 0.0015  # still seated in its carrier, ready to pick up
