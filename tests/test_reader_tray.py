"""The reader's tray in the MuJoCo bench: in a run with the MuJoCo arm, the read step slides
the tray in with the plate, measures, and slides it back out, in the physics (so the 3D view
and the replay show it). The measurement itself is still the mock's. Every number checked
here is a SIMULATION number."""

import threading
import time
from pathlib import Path

import pytest

from benchpilot.drivers import Command, make_drivers
from benchpilot.drivers import world as W
from benchpilot.drivers.mujoco_reader import MujocoPlateReader
from benchpilot.faults import Fault, FaultKind
from benchpilot.orchestrator import FailureCategory, Orchestrator, RunState
from benchpilot.plan import load_plan
from benchpilot.sim import layout as L

ROOT = Path(__file__).resolve().parents[1]


def run(plan, tmp_path, *faults, setup="standard"):
    plan = plan.with_timing(timeout_s=10.0, retry_delay_s=0.0)
    drivers = make_drivers(ot2="fake", arm="mujoco", base_dir=ROOT, time_scale=0, faults=list(faults), setup=setup)
    drivers["arm"].build()
    frames = []
    drivers["arm"].watch(lambda msg: frames.append(msg) if msg.get("kind") == "frame" else None)
    result = Orchestrator(plan, drivers, runs_dir=tmp_path, abort_timeout_s=1.0).run()
    return result, drivers, frames


def ys(frames, bench, body):
    """The y of one body in every recorded 3D-view frame."""
    from benchpilot.sim.view3d import dynamic_bodies

    k = dynamic_bodies(bench.m).index(bench.m.body(body).id)
    return [f["p"][7 * k + 1] for f in frames]


def reader_cmd(action, **params):
    return Command(step_id=f"reader_{action}", action=action, params=params)


@pytest.mark.parametrize("setup", ["standard", "centrifuge"])
def test_the_plate_rides_into_the_reader_for_the_read(plan, tmp_path, setup):
    result, drivers, frames = run(plan, tmp_path, setup=setup)
    assert result.state == RunState.DONE and result.qc_passed is True
    reader, b = drivers["reader"], drivers["arm"].bench
    assert isinstance(reader, MujocoPlateReader)
    tray, plate = ys(frames, b, "reader_tray"), ys(frames, b, "plate")
    y_open = L.READER_TRAY_OPEN[1]
    # the tray started in (closed, as the reader's record has it), went out for the arm,
    # in for the read, and ended out
    assert min(tray[: len(tray) // 4]) == pytest.approx(y_open - L.READER_TRAY_TRAVEL, abs=0.002)
    inside = [i for i, y in enumerate(tray) if y < y_open - L.READER_TRAY_TRAVEL + 0.002]
    later = [i for i in inside if i > len(tray) // 3]  # after the run's start
    assert later, "the tray never slid in during the read"
    i = later[len(later) // 2]
    assert plate[i] == pytest.approx(tray[i], abs=0.005)  # the plate went in with it
    assert plate[i] < L.READER_FRONT_Y  # behind the reader's front face: inside the box
    assert tray[-1] == pytest.approx(y_open, abs=0.002)
    assert b.report.arm_hits == {} and b.report.plate_hits == {}
    assert drivers["arm"].world.reader_tray_open is True
    assert b.plate_location() == W.HOTEL


def test_the_tray_starts_closed_and_the_arm_waits_for_it(tmp_path):
    drivers = make_drivers(ot2="fake", arm="mujoco", base_dir=ROOT, time_scale=0)
    arm, reader = drivers["arm"], drivers["reader"]
    arm.connect()
    reader.connect()
    assert arm.bench.tray_closed() and not arm.world.reader_tray_open
    with arm.world.lock:
        arm.world.plate_location = W.HOTEL
    r = arm.execute(Command(step_id="a", action="move_plate",
                            params={"source": W.HOTEL, "destination": W.READER_TRAY}), 30)
    assert not r.ok and r.error_code == "TRAY_CLOSED"
    assert reader.execute(reader_cmd("open_tray"), 10).ok
    assert not arm.bench.tray_closed() and arm.world.reader_tray_open


def test_the_tray_will_not_close_on_the_arm():
    drivers = make_drivers(ot2="fake", arm="mujoco", base_dir=ROOT, time_scale=0)
    arm, reader = drivers["arm"], drivers["reader"]
    arm.connect()
    reader.connect()
    assert reader.execute(reader_cmd("open_tray"), 10).ok
    b = arm.bench
    for k in ("tuck", "above"):
        b.move_to(b.pose(W.READER_TRAY, k))
        assert not b.arm_near_reader_tray()  # high above the tray: clear of it
    b.move_to(b.pose(W.READER_TRAY, "grasp"))  # the jaws down beside the tray, as when placing
    r = reader.execute(reader_cmd("close_tray"), 10)
    assert not r.ok and r.error_code == "ARM_IN_THE_WAY" and r.retryable
    assert not b.tray_closed() and arm.world.reader_tray_open


def test_a_hung_read_leaves_the_plate_on_the_open_tray(plan, tmp_path):
    result, drivers, _ = run(plan, tmp_path, Fault("reader_read", FaultKind.HANG))
    assert result.state == RunState.FAILED and result.failure_category == FailureCategory.TIMEOUT
    b = drivers["arm"].bench
    assert not b.tray_closed() and drivers["arm"].world.reader_tray_open
    assert b.plate_location() == W.READER_TRAY  # on the open tray, where the arm can reach it


def test_a_glitchy_read_is_retried_and_slides_in_once(plan, tmp_path):
    result, drivers, _ = run(plan, tmp_path, Fault("reader_read", FaultKind.TRANSIENT))
    assert result.state == RunState.DONE
    assert drivers["reader"].executions["reader_read"] == 2


def test_an_abort_mid_read_stops_the_tray_and_says_where_it_is():
    drivers = make_drivers(ot2="fake", arm="mujoco", base_dir=ROOT, time_scale=0)
    arm, reader = drivers["arm"], drivers["reader"]
    arm.connect()
    reader.connect()
    assert reader.execute(reader_cmd("open_tray"), 10).ok
    b = arm.bench
    for src, dst in ((W.HOTEL, W.OT2_SLOT_1), (W.OT2_SLOT_1, W.READER_TRAY)):
        assert arm.execute(Command(step_id=f"{src}-{dst}", action="move_plate",
                                   params={"source": src, "destination": dst}), 60).ok
    b.speed = 1.0  # real time, so the abort lands while the tray slides in
    out = {}
    t = threading.Thread(target=lambda: out.update(r=reader.execute(reader_cmd("read", wavelength_nm=600), 30)))
    t.start()
    end = time.monotonic() + 10
    while b.d.xpos[b.tray_body][1] > L.READER_TRAY_OPEN[1] - 0.03:  # wait until it is on its way in
        assert time.monotonic() < end
        time.sleep(0.01)
    reader.abort()
    t.join(5)
    assert not t.is_alive()
    assert out["r"].error_code == "ABORTED"
    y = b.d.xpos[b.tray_body][1]
    assert L.READER_TRAY_OPEN[1] - L.READER_TRAY_TRAVEL + 0.005 < y < L.READER_TRAY_OPEN[1] - 0.005  # part way
    assert arm.world.reader_tray_open == (not b.tray_closed())
    assert b.plate_location() == W.READER_TRAY  # the plate is still on its tray


def test_the_stand_in_arm_keeps_the_mock_reader():
    drivers = make_drivers(ot2="fake", arm="fake", base_dir=ROOT)
    assert not isinstance(drivers["reader"], MujocoPlateReader)
