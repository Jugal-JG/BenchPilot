"""Milestone 4: the MuJoCo bench. Every number checked here is a SIMULATION number."""

import math
import re
from pathlib import Path

import numpy as np
import pytest

from benchpilot.drivers import world as W
from benchpilot.sim import kinematics as K
from benchpilot.sim import layout as L
from benchpilot.sim.bench import Bench, BenchError
from benchpilot.sim.scene import build_model

ROOT = Path(__file__).resolve().parents[1]

# How far off a placement may be and still count as good (simulation bound, chosen for this test).
MAX_PLACEMENT_MM = 1.0
# How deep one part may sit inside another and still count as "touching, not overlapping"
# (simulation bound: soft contacts in MuJoCo always overlap a little when they press).
MAX_OVERLAP_MM = 0.5


@pytest.fixture(scope="module")
def cycle():
    """Run the whole hotel -> OT-2 slot 1 -> reader -> hotel cycle once, headless, measuring every
    physics step how deep any arm part sits in any bench part (about 20 s)."""
    stops = []
    bench = Bench(check_clearance=True)
    report = bench.run_cycle(on_stop=lambda label: stops.append((label, bench.plate_location())))
    return bench, report, stops


# --- consistency with the Opentrons side ------------------------------------------------------


def test_location_names_match_the_orchestrator_world():
    assert set(L.nests()) == {W.HOTEL, W.OT2_SLOT_1, W.READER_TRAY}


def test_slot_1_comes_from_the_opentrons_deck_definition():
    x0, y0, w, d = L.ot2_slots()["1"]
    assert (x0, y0, w, d) == (0.0, 0.0, 128.0, 86.0)  # Opentrons ot2_standard deck, slot 1
    assert len(L.ot2_slots()) == 12
    n = L.nests()[W.OT2_SLOT_1]
    assert (n.x, n.y) == pytest.approx(L.deck_to_world(64.0, 43.0))


def test_protocol_puts_the_plate_in_the_slot_the_arm_uses():
    src = (ROOT / "protocols" / "water_transfer.py").read_text(encoding="utf-8")
    m = re.search(r'load_labware\(\s*"([^"]+)"\s*,\s*(\d+)\s*,\s*"assay plate"', src)
    assert m, "plate load_labware line not found in the protocol"
    assert m.group(1) == L.PLATE_LOAD_NAME
    assert m.group(2) == "1"


def test_plate_size_matches_opentrons_labware_definition():
    from opentrons_shared_data.labware import load_definition

    dims = load_definition(L.PLATE_LOAD_NAME, 3)["dimensions"] if _has_v(3) else load_definition(L.PLATE_LOAD_NAME, 2)["dimensions"]
    assert L.PLATE_X * 1000 == pytest.approx(dims["xDimension"], abs=0.02)
    assert L.PLATE_Y * 1000 == pytest.approx(dims["yDimension"], abs=0.02)  # plan says 85.48, Opentrons 85.47
    assert L.PLATE_Z * 1000 == pytest.approx(dims["zDimension"], abs=0.02)
    assert len(L.plate_wells()) == 96


def _has_v(version):
    from opentrons_shared_data.labware import load_definition

    try:
        load_definition(L.PLATE_LOAD_NAME, version)
        return True
    except Exception:
        return False


def test_plate_was_not_scaled_because_the_gripper_is_wide_enough():
    kin = K.ArmKinematics()
    widest = kin.jaw_gap(kin.m.joint("gripper").range[1])
    assert widest > L.PLATE_Y + K.OPEN_EXTRA  # opens past the plate's short side with room to spare


# --- the model and the taught poses ------------------------------------------------------------


def test_bench_model_builds_and_nothing_overlaps_at_rest():
    """The bench as a run starts it: arm at home, plate settled in the hotel. (MuJoCo's own zero
    pose, arm stretched straight out, is never used: it would reach into the OT-2's gantry.)"""
    from benchpilot.sim.clearance import overlaps

    bench = Bench()
    m, d = bench.m, bench.d
    arm = m.geom_contype == 1
    deep = [i for i in range(d.ncon) if d.contact[i].dist < -0.0005 and (arm[d.contact[i].geom1] or arm[d.contact[i].geom2])]
    assert deep == []
    assert overlaps(m, d, bench.all_arm_geoms, bench.bench_geoms, tol=0.0005) == []


def test_taught_poses_still_fit_the_layout():
    """Catches a stale sim/taught_poses.yaml after someone moves the bench."""
    kin = K.ArmKinematics()
    poses = K.load_poses()
    ref = poses["gripper"]["reference"]
    for name, nest in L.nests().items():
        for kind, dz in (("grasp", K.GRASP_HEIGHT), ("above", K.GRASP_HEIGHT + K.ABOVE_HEIGHT)):
            p = poses["locations"][name][kind]
            f = kin.fk(p["q"], ref)
            err = np.linalg.norm(f["tcp"] - np.array(p["target_m"]))
            assert err < 0.0005, f"{name} {kind}: {err * 1000:.2f} mm off - run  python -m benchpilot.sim teach"
            # the target is the nest, slid sideways by at most a few mm to set the fixed jaw's clearance
            side = math.hypot(p["target_m"][0] - nest.x, p["target_m"][1] - nest.y)
            assert side < 0.003, f"{name} {kind}: target {side * 1000:.2f} mm from the nest - re-teach"
            assert p["target_m"][2] == pytest.approx(nest.seat_z + dz, abs=1e-5)
            assert f["approach"][2] < -0.99  # pointing (almost) straight down


def test_every_arm_path_is_clear_of_the_bench_and_itself():
    kin = K.ArmKinematics()
    assert K.check_paths(kin, K.load_poses(), samples=31) == 24  # 8 moves per place x 3 places


# --- the cycle ------------------------------------------------------------------------------------


def test_cycle_visits_hotel_slot1_reader_hotel_in_order(cycle):
    _bench, report, stops = cycle
    assert stops == [("start", W.HOTEL), ("ot2_slot_1", W.OT2_SLOT_1),
                     ("reader_closed", W.READER_TRAY), ("hotel", W.HOTEL)]
    assert [(l["from"], l["to"], l["location_after"]) for l in report.legs] == [
        (W.HOTEL, W.OT2_SLOT_1, W.OT2_SLOT_1),
        (W.OT2_SLOT_1, W.READER_TRAY, W.READER_TRAY),
        (W.READER_TRAY, W.HOTEL, W.HOTEL),
    ]
    assert report.final_location == W.HOTEL


def test_slot_1_placement_error_is_small(cycle):
    _bench, report, _ = cycle
    slot1 = next(p for p in report.placements if p.nest == W.OT2_SLOT_1)
    assert slot1.dist_mm < MAX_PLACEMENT_MM
    assert abs(slot1.dz_mm) < 0.5  # sitting on the deck, not perched on a clip
    assert abs(slot1.yaw_deg) < 2.0
    for p in report.placements:
        assert p.dist_mm < MAX_PLACEMENT_MM, p


def test_nothing_crashes_into_the_bench(cycle):
    _bench, report, _ = cycle
    assert report.arm_hits == {}
    assert report.plate_hits == {}


# --- milestone 5 review: the two bugs seen in the viewer -------------------------------------------
# 1. the jaws closed 3.7 mm into the plate (the arm and the plate did not collide)
# 2. the arm went 36 mm into the plate reader's housing (drawn-only, so no contact ever reported it)


def test_no_part_of_the_arm_enters_any_bench_part_during_a_cycle(cycle):
    """Every physics step of a full cycle: every arm part (drawn meshes and collision shapes)
    against every bench part, collidable or drawn-only. Would have caught bug 2 (36 mm)."""
    bench, report, _ = cycle
    assert bench.check_clearance
    drawn_only = [g for g in bench.bench_geoms if bench.m.geom_contype[g] == 0]
    assert drawn_only, "the check must include drawn-only bench parts"
    deep = {part: mm for part, mm in report.clearance_mm.items() if mm > MAX_OVERLAP_MM}
    assert deep == {}, f"arm inside bench parts (mm, simulation): {deep}"


def test_jaws_touch_the_plate_without_sinking_in_when_gripping(cycle):
    """In the physics, right after the jaws close at each place (the gripper's force limit stops
    them on the plate): the jaws touch the plate (some overlap: they press) but no arm part is
    more than 0.5 mm in. Would have caught bug 1 (3.7 mm)."""
    _bench, report, _ = cycle
    assert set(report.grip_overlap_mm) == {W.HOTEL, W.OT2_SLOT_1, W.READER_TRAY}
    for place, mm in report.grip_overlap_mm.items():
        assert 0.0 < mm <= MAX_OVERLAP_MM, (place, mm)
    assert report.plate_overlap_mm <= MAX_OVERLAP_MM  # at any time, carrying included
    # milestone 12: held by friction, the plate barely moves in the jaws (slip limit 3 mm)
    assert set(report.grip_slip_mm) == {W.HOTEL, W.OT2_SLOT_1, W.READER_TRAY}
    assert all(v < 1.0 for v in report.grip_slip_mm.values()), report.grip_slip_mm


def test_taught_grip_touches_without_sinking_in_with_the_plate_exactly_in_its_nest():
    """The same check without physics: arm at each taught grasp pose, jaws closed to where they
    first touch the plate, plate exactly in its nest. (Milestone 12: the taught grip aims 1.5 mm
    further; in the physics the gripper's force limit stops the jaw on the plate.)"""
    from benchpilot.sim.clearance import overlaps

    kin = K.ArmKinematics()
    poses = K.load_poses()
    arm = kin.moving_jaw_geoms + kin.fixed_side_geoms
    for name, nest in L.nests().items():
        loc = poses["locations"][name]
        assert loc["grip"]["q"] < loc["grip"]["touch_q"]  # the command squeezes past touching
        kin.pose_with_plate(loc["grasp"]["q"], loc["grip"]["touch_q"], nest)
        hits = overlaps(kin.m, kin.d, arm, [kin.plate_geom])
        deepest = hits[0][0] * 1000 if hits else 0.0
        assert deepest <= MAX_OVERLAP_MM, (name, deepest)
        assert abs(kin.clearance_to_plate(kin.moving_jaw_geoms)) < 0.0002  # the moving jaw just reaches the plate
        assert 0.0 < kin.clearance_to_plate(kin.fixed_side_geoms) < 0.001  # fixed jaw just outside it
        # and with the jaws open, the moving jaw is well clear (room to come down around the plate)
        kin.pose_with_plate(loc["grasp"]["q"], poses["gripper"]["open"], nest)
        assert kin.clearance_to_plate(kin.moving_jaw_geoms) > 0.010


def test_jaws_cannot_pass_through_the_plate():
    """The arm and the plate collide: told to close to the old setting (jaw tips at the plate's
    nominal width, 3.7 mm too far), the jaw pushes on the plate instead of passing through it."""
    bench = Bench()
    g = bench.poses["gripper"]
    bench.move_to(bench.pose(W.HOTEL, "tuck"), gripper=g["open"])
    bench.move_to(bench.pose(W.HOTEL, "above"))
    bench.move_to(bench.pose(W.HOTEL, "grasp"))
    bench.set_gripper(g["reference"])
    bench._run(0.3)
    assert bench.arm_plate_overlap() * 1000 < 1.0  # was 3.7 mm with no arm-plate contact
    assert bench.plate_location() == W.HOTEL  # pushed a little, still in its clips


def test_every_solid_bench_part_is_collidable():
    """Only parts with a stated reason may be drawn-only (scene.py's docstring lists them)."""
    m = build_model()
    bench_bodies = {"world", "ot2", "hotel", "reader", "reader_tray"}
    drawn_only = [m.geom(g).name for g in range(m.ngeom)
                  if m.body(m.geom_bodyid[g]).name in bench_bodies and m.geom_contype[g] == 0]
    assert all(n.startswith("deck_slot_") for n in drawn_only), drawn_only  # painted slot outlines
    housing = [m.geom(g) for g in range(m.ngeom) if m.geom(g).name.startswith("reader_housing")]
    assert len(housing) == 5 and all(g.contype and g.conaffinity for g in housing)
    # the arm's collision shapes and the plate collide (contype of one meets conaffinity of the other)
    plate, jaw = m.geom("plate_body"), m.geom("moving_jaw_box2")
    assert (plate.contype & jaw.conaffinity) or (jaw.contype & plate.conaffinity)


def test_reader_housing_is_clear_of_the_arm_at_the_reader():
    """Quick check of bug 2 without physics: at the reader's grasp pose, jaws open or closed, the
    nearest arm part is at least 15 mm from the housing (simulation bound)."""
    from benchpilot.sim.clearance import signed_distance

    kin = K.ArmKinematics()
    poses = K.load_poses()
    loc, nest = poses["locations"][W.READER_TRAY], L.nests()[W.READER_TRAY]
    housing = [g for g in range(kin.m.ngeom) if kin.m.geom(g).name.startswith("reader_housing")]
    for grip in (poses["gripper"]["open"], loc["grip"]["q"]):
        for kind in ("grasp", "above"):
            kin.pose_with_plate(loc[kind]["q"], grip, nest)
            gap = min(signed_distance(kin.m, kin.d, a, h)
                      for a in kin.moving_jaw_geoms + kin.fixed_side_geoms for h in housing)
            assert gap > 0.015, (kind, grip, gap)


def test_closed_tray_carries_the_plate_into_the_housing_without_overlap(cycle):
    """With the tray in, the plate sits inside the housing's slot, not in solid geometry."""
    import mujoco

    from benchpilot.sim.clearance import overlaps

    bench = Bench()
    bench.set_tray(closed=True)  # empty tray first: it must not overlap the housing either
    tray = [g for g in range(bench.m.ngeom) if bench.m.geom_bodyid[g] == bench.tray_body]
    housing = [g for g in bench.bench_geoms if bench.m.geom(g).name.startswith("reader_housing")]
    assert overlaps(bench.m, bench.d, tray, housing) == []
    # now a plate on the closed tray
    n = bench.nest_now(W.READER_TRAY)
    adr = bench.m.joint("plate_free").qposadr[0]
    bench.d.qpos[adr:adr + 3] = [n.x, n.y, n.plate_center_z]
    bench.d.qpos[adr + 3:adr + 7] = [math.cos(n.yaw / 2), 0, 0, math.sin(n.yaw / 2)]
    mujoco.mj_forward(bench.m, bench.d)
    assert overlaps(bench.m, bench.d, [bench.plate_geom], housing) == []
    # and the whole plate is behind the housing's front face (inside the reader)
    assert n.y + L.PLATE_Y / 2 < L.READER_FRONT_Y


def test_plate_location_reads_floor_when_dropped():
    bench = Bench()
    import mujoco

    adr = bench.m.joint("plate_free").qposadr[0]
    bench.d.qpos[adr:adr + 3] = [0.0, 0.40, 0.2]  # off to the side of everything
    mujoco.mj_forward(bench.m, bench.d)
    bench._run(1.0)
    assert bench.plate_location() == W.FLOOR


def test_grasp_check_refuses_an_empty_nest():
    """The grip must never start holding a plate that is not between the jaws."""
    import mujoco

    bench = Bench()
    adr = bench.m.joint("plate_free").qposadr[0]
    bench.d.qpos[adr:adr + 3] = [0.0, 0.40, 0.0072]  # plate moved away, on the floor
    mujoco.mj_forward(bench.m, bench.d)
    with pytest.raises(BenchError, match="plate should be at hotel"):
        bench.move_plate(W.HOTEL, W.OT2_SLOT_1)
    with pytest.raises(BenchError, match="grasp check failed"):
        bench.pick(W.HOTEL)  # go anyway: the check, not the location bookkeeping, must stop it
    assert bench.holding is False


def test_closing_the_jaws_does_not_shove_the_plate():
    """Milestone 12: the jaws close on the plate where it sits; the moving jaw pushes it onto the
    fixed pad (about the fixed jaw's 0.4 mm clearance) and no further."""
    bench = Bench()
    g = bench.poses["gripper"]
    bench.move_to(bench.pose(W.HOTEL, "tuck"), gripper=g["open"])
    bench.move_to(bench.pose(W.HOTEL, "above"))
    bench.move_to(bench.pose(W.HOTEL, "beside"))
    bench.move_to(bench.pose(W.HOTEL, "grasp"))
    before = bench.d.xpos[bench.plate_body].copy()
    bench.set_gripper(bench.grip(W.HOTEL))
    bench._settle_gripper()
    assert np.linalg.norm(bench.d.xpos[bench.plate_body] - before) < 0.001
    assert not math.isnan(float(bench.d.qpos[0]))


# --- milestone 5 review: the Opentrons deck-direction conversion ------------------------------


def _plate_at_slot_1_nudged(deck_dx_mm, deck_dy_mm):
    """A bench with the plate sitting in slot 1, nudged by the given Opentrons-deck offset.
    Written out independently of layout.deck_to_world: on this bench the OT-2 faces the arm,
    so deck +x is world -y and deck +y is world +x."""
    import mujoco

    bench = Bench()
    n = L.nests()[W.OT2_SLOT_1]
    adr = bench.m.joint("plate_free").qposadr[0]
    bench.d.qpos[adr:adr + 3] = [n.x + deck_dy_mm * L.MM, n.y - deck_dx_mm * L.MM, n.plate_center_z]
    bench.d.qpos[adr + 3:adr + 7] = [math.cos(n.yaw / 2), 0, 0, math.sin(n.yaw / 2)]
    mujoco.mj_forward(bench.m, bench.d)  # no physics steps: the plate stays exactly where it was put
    return bench


def test_deck_to_world_directions():
    x0, y0 = L.deck_to_world(0, 0)
    x1, y1 = L.deck_to_world(1, 0)  # +1 mm along deck x
    assert (x1 - x0, y1 - y0) == pytest.approx((0.0, -0.001))
    x2, y2 = L.deck_to_world(0, 1)  # +1 mm along deck y
    assert (x2 - x0, y2 - y0) == pytest.approx((0.001, 0.0))


@pytest.mark.parametrize("deck_dx, deck_dy", [(1.0, 0.0), (0.0, 1.0), (-2.0, 0.5)])
def test_slot_1_placement_is_reported_in_opentrons_deck_directions(deck_dx, deck_dy):
    """Nudge the plate +1 mm along deck x: the report must say deck x is about +1, not -1 or 0.
    Catches the deck-direction conversion being switched off or flipped."""
    p = _plate_at_slot_1_nudged(deck_dx, deck_dy).placement(W.OT2_SLOT_1)
    assert p.dx_mm == pytest.approx(deck_dx, abs=0.01)
    assert p.dy_mm == pytest.approx(deck_dy, abs=0.01)
    assert p.dist_mm == pytest.approx(math.hypot(deck_dx, deck_dy), abs=0.01)
    assert p.dz_mm == pytest.approx(0.0, abs=0.01)
