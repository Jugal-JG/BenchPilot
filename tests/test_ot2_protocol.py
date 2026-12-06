"""Milestone 3: the OT-2 protocol runs in Opentrons' simulator, its log becomes
volume per well, and the mock reader checks those volumes.

"Done when": the good protocol passes, and a misspelled labware name fails preflight.
The tests marked `sim` start Opentrons' simulator (about 3-4 s each).
"""

import threading
import time
from pathlib import Path

import pytest

from benchpilot.drivers import Command, PlateState, SimOT2, make_drivers, measure_plate
from benchpilot.drivers.ot2_sim import volumes_from_moves
from benchpilot.drivers.world import OT2_SLOT_1, WELLS_96
from benchpilot.orchestrator import FailureCategory, Orchestrator, RunState

from conftest import events

ROOT = Path(__file__).resolve().parents[1]
GOOD = "protocols/water_transfer.py"
TYPO = "tests/protocols/water_transfer_typo.py"
SHORT = "tests/protocols/water_transfer_80ul.py"
READ_PARAMS = {"wells": "all", "expected_volume_ul": 100, "tolerance_pct": 5, "dye_abs_per_cm": 1.0}


def with_protocol(plan, protocol):
    steps = [s.model_copy(update={"params": {**s.params, "protocol": protocol}}) if s.action == "run_protocol" else s
             for s in plan.steps]
    return plan.model_copy(update={"steps": steps})


def run_with_sim(plan, tmp_path, protocol):
    plan = with_protocol(plan, protocol).with_timing(retry_delay_s=0.0)
    drivers = make_drivers(ot2="sim", arm="mujoco", base_dir=ROOT, time_scale=0)  # the full simulation
    return Orchestrator(plan, drivers, runs_dir=tmp_path).run(), drivers


# --- the "Done when" checks ------------------------------------------------------


@pytest.mark.sim
def test_good_protocol_passes(plan, tmp_path):
    result, drivers = run_with_sim(plan, tmp_path, GOOD)

    assert result.state == RunState.DONE
    assert result.qc_passed is True
    plate = drivers["arm"].world.plate
    assert plate.load_name == "corning_96_wellplate_360ul_flat"  # geometry came from Opentrons' definition
    assert plate.volumes_ul == {w: 100.0 for w in WELLS_96}  # simulator log -> exactly 100 uL per well
    checked = events(result.log_path, "step_checked")
    assert checked[0]["checked_step"] == "ot2_run_protocol"
    assert checked[0]["data"]["wells_filled"] == 96
    assert checked[0]["data"]["tips_used"] == 1


@pytest.mark.sim
def test_misspelled_labware_fails_preflight(plan, tmp_path):
    result, drivers = run_with_sim(plan, tmp_path, TYPO)

    assert result.state == RunState.FAILED
    assert result.failure_category == FailureCategory.PREFLIGHT_FAILED
    assert result.failed_step == "preflight"
    assert "corning_96_wellplate_360ul_flatt" in result.message
    assert "line 31" in result.message  # points at the offending protocol line
    # nothing moved: the arm never ran a step and the plate is still in the hotel
    assert sum(drivers["arm"].executions.values()) == 0
    assert drivers["arm"].world.plate_location == "hotel"


# --- more checks ----------------------------------------------------------------


@pytest.mark.sim
def test_wrong_volume_protocol_completes_but_fails_qc(plan, tmp_path):
    result, drivers = run_with_sim(plan, tmp_path, SHORT)

    assert result.state == RunState.DONE  # every machine did its job safely...
    assert result.qc_passed is False  # ...but the liquid result is wrong
    qc = result.step_results["reader_read"].data["qc"]
    assert len(qc["wells_out_of_tolerance"]) == 96
    assert 78 < qc["mean_ul"] < 82
    assert events(result.log_path, "qc_result")[0]["passed"] is False


@pytest.mark.sim
def test_abort_kills_a_running_simulation():
    from benchpilot.drivers import FakeWorld

    world = FakeWorld(plate_location=OT2_SLOT_1)
    ot2 = SimOT2(world=world, base_dir=ROOT)
    ot2.connect()
    box = {}
    worker = threading.Thread(target=lambda: box.update(r=ot2.execute(
        Command(step_id="x", action="run_protocol", params={"protocol": GOOD}), 30)))
    worker.start()
    time.sleep(0.5)  # simulator is still loading Opentrons
    t0 = time.monotonic()
    ot2.abort()
    worker.join(5)
    assert not worker.is_alive()
    assert time.monotonic() - t0 < 3
    assert box["r"].error_code == "ABORTED"
    assert world.plate.volumes_ul == {}  # nothing was pipetted


def test_missing_protocol_file_fails_preflight(plan, tmp_path):
    result, _ = run_with_sim(plan, tmp_path, "protocols/does_not_exist.py")
    assert result.failure_category == FailureCategory.PREFLIGHT_FAILED
    assert "not found" in result.message


def test_volumes_from_moves():
    moves = [
        {"kind": "aspirate", "volume_ul": 100, "slot": "3", "well": "A1"},
        {"kind": "dispense", "volume_ul": 100, "slot": "1", "well": "A1"},
        {"kind": "dispense", "volume_ul": 50, "slot": "1", "well": "B1"},
        {"kind": "aspirate", "volume_ul": 20, "slot": "1", "well": "B1"},  # e.g. mixing / moving liquid out
        {"kind": "dispense", "volume_ul": 20, "slot": "1", "well": "B1"},
    ]
    assert volumes_from_moves(moves, "1") == {"A1": 100.0, "B1": 50.0}
    assert volumes_from_moves(moves, "3") == {"A1": -100.0}


# --- the mock reader's measurement model ----------------------------------------


def test_reader_physics_100ul_in_a_corning_well():
    plate = PlateState(volumes_ul={w: 100.0 for w in WELLS_96})
    data = measure_plate(plate, {**READ_PARAMS, "noise_sd_abs": 0}, seed="s")
    # 100 uL / 36.96 mm^2 = 2.706 mm of liquid -> 0.045 + 1.0 x 0.2706 = 0.3156
    assert data["absorbance"]["A1"] == pytest.approx(0.3156, abs=1e-4)
    assert data["estimated_volume_ul"]["H12"] == pytest.approx(100.0, abs=0.1)
    assert data["qc"]["passed"] is True


def test_reader_flags_exactly_the_bad_wells():
    vols = {w: 100.0 for w in WELLS_96}
    vols["C7"] = 0.0  # missed well
    vols["H1"] = 90.0  # 10% short
    vols["A2"] = 104.0  # 4% over: still within 5%
    data = measure_plate(PlateState(volumes_ul=vols), READ_PARAMS, seed="s")
    assert data["qc"]["passed"] is False
    assert sorted(data["qc"]["wells_out_of_tolerance"]) == ["C7", "H1"]


def test_reader_noise_is_repeatable_and_small():
    plate = PlateState(volumes_ul={w: 100.0 for w in WELLS_96})
    a = measure_plate(plate, READ_PARAMS, seed="same")
    b = measure_plate(plate, READ_PARAMS, seed="same")
    assert a == b
    assert a["qc"]["cv_pct"] < 2  # noise ~0.7 uL per well, far inside the 5 uL tolerance
