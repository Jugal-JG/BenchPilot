"""Milestone 8: the REST API (plain Python mode) and the orchestrator's abort.

Every run here uses fake machines (or the MuJoCo arm in the last test), so all
numbers are simulation numbers. The same RunManager runs the ROS 2 mode; its
end-to-end tests are in ros2/src/benchpilot_ros/test/test_api_ros.py.
"""

from __future__ import annotations

import threading
import time

import pytest
from fastapi.testclient import TestClient

from benchpilot.api.app import create_app
from benchpilot.api.live import RunView, view_from_log
from benchpilot.api.runner import PlainBackend, RunManager
from benchpilot.drivers import make_fake_drivers
from benchpilot.faults import Fault, FaultKind
from benchpilot.orchestrator import FailureCategory, Orchestrator, RunState

from conftest import PLAN_PATH, events, read_log

ROOT = PLAN_PATH.parents[1]
SLOW = 0.5  # fake machines at half speed: a fake arm move takes 2 s, long enough to abort mid-move


@pytest.fixture
def manager(tmp_path):
    m = RunManager(PlainBackend(), root=ROOT, runs_dir=tmp_path / "runs")
    yield m
    if m.busy:
        m.abort()
        m.wait(20)


@pytest.fixture
def client(manager):
    return TestClient(create_app(manager))


def wait_until(fn, timeout=10.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        value = fn()
        if value:
            return value
        time.sleep(0.02)
    raise AssertionError("timed out waiting")


# --- the orchestrator's abort ---------------------------------------------------------


def test_abort_during_a_hung_step_stops_at_once_not_at_the_timeout(plan, tmp_path):
    slow = plan.with_timing(timeout_s=30, retry_delay_s=0)
    drivers = make_fake_drivers(time_scale=0.01, faults=[Fault("arm_ot2_to_reader", FaultKind.HANG)])
    orch = Orchestrator(slow, drivers, runs_dir=tmp_path)
    box = {}
    t = threading.Thread(target=lambda: box.update(r=orch.run()))
    t.start()
    wait_until(lambda: orch.current_step == "arm_ot2_to_reader")
    time.sleep(0.2)
    t0 = time.monotonic()
    assert orch.request_abort("test") is True
    t.join(10)
    assert not t.is_alive()
    assert time.monotonic() - t0 < 5  # the step's timeout is 30 s
    r = box["r"]
    assert r.state == RunState.FAILED
    assert r.failure_category == FailureCategory.OPERATOR_ABORT
    assert r.failed_step == "arm_ot2_to_reader"
    assert [e["machine"] for e in events(r.log_path, "abort_sent")] == ["arm", "ot2", "reader"]
    assert events(r.log_path, "abort_requested")[0]["step_id"] == "arm_ot2_to_reader"
    assert read_log(r.log_path)[-1]["failure_category"] == "OPERATOR_ABORT"
    assert orch.request_abort() is False  # already over


def test_abort_during_preflight(plan, tmp_path):
    drivers = make_fake_drivers(time_scale=0.01, faults=[Fault("ot2", FaultKind.STATUS_GLITCH, 2)])
    slow = plan.model_copy(update={"steps": [plan.steps[0].model_copy(update={"retry_delay_s": 5})]
                                   + plan.steps[1:]})
    orch = Orchestrator(slow, drivers, runs_dir=tmp_path)
    box = {}
    t = threading.Thread(target=lambda: box.update(r=orch.run()))
    t.start()
    wait_until(lambda: orch.state == RunState.PREFLIGHT)
    time.sleep(0.3)  # now waiting between the OT-2's status checks
    orch.request_abort()
    t.join(5)
    assert box["r"].failure_category == FailureCategory.OPERATOR_ABORT
    assert box["r"].failed_step == "preflight"


def test_abort_before_run_starts_still_goes_through_preflight_state(plan, tmp_path):
    orch = Orchestrator(plan, make_fake_drivers(time_scale=0), runs_dir=tmp_path)
    orch.request_abort()
    r = orch.run()
    assert r.failure_category == FailureCategory.OPERATOR_ABORT
    states = [e["to_state"] for e in events(r.log_path, "state_changed")]
    assert states == ["PREFLIGHT", "SAFE_STOP", "FAILED"]


# --- the REST routes --------------------------------------------------------------------


def test_list_plans(client):
    plans = client.get("/api/plans").json()
    water = next(p for p in plans if p["id"] == "water_run")
    assert water["valid"] and water["n_steps"] == 7 and water["machines"] == ["arm", "ot2", "reader"]
    assert water["steps"][0]["id"] == "preflight"


def test_health_says_mode_and_simulated(client):
    h = client.get("/api/health").json()
    assert h["mode"] == "plain" and h["simulated"] is True and h["busy"] is False


def test_start_status_second_start_refused_abort(client, manager):
    r = client.post("/api/runs", json={"plan": "water_run", "arm": "fake", "ot2": "fake", "speed": SLOW})
    assert r.status_code == 202
    run_id = r.json()["run_id"]

    # one run at a time
    again = client.post("/api/runs", json={"plan": "water_run", "arm": "fake", "ot2": "fake"})
    assert again.status_code == 409
    assert again.json()["detail"]["run_id"] == run_id

    # live status: wait until the arm is moving
    wait_until(lambda: client.get("/api/runs/current").json()["current_step"] == "arm_hotel_to_ot2")
    now = client.get(f"/api/runs/{run_id}").json()
    assert now["state"] == "RUNNING" and now["machines"]["arm"]["state"] == "BUSY"
    assert now["steps"][0]["status"] == "ok" and now["steps"][1]["status"] == "running"

    a = client.post("/api/runs/current/abort")
    assert a.status_code == 202 and a.json()["run_id"] == run_id
    assert manager.wait(10)

    done = client.get("/api/runs/current").json()
    assert done["state"] == "FAILED" and done["finished"]
    assert done["failure_category"] == "OPERATOR_ABORT"
    assert done["failed_step"] == "arm_hotel_to_ot2"
    assert done["steps"][1]["status"] == "aborted"
    assert {m["state"] for m in done["machines"].values()} <= {"ABORTED", "IDLE"}
    assert done["machines"]["arm"]["state"] == "ABORTED"

    # nothing to abort now
    assert client.post("/api/runs/current/abort").status_code == 409
    # and a new run may start
    r2 = client.post("/api/runs", json={"plan": "water_run", "arm": "fake", "ot2": "fake", "speed": 100})
    assert r2.status_code == 202
    assert manager.wait(10)
    assert client.get("/api/runs/current").json()["state"] == "DONE"


def test_abort_by_run_id_must_match(client, manager):
    client.post("/api/runs", json={"plan": "water_run", "arm": "fake", "ot2": "fake", "speed": SLOW})
    assert client.post("/api/runs/someotherrun/abort").status_code == 409
    run_id = manager.current()["run_id"]
    assert client.post(f"/api/runs/{run_id}/abort").status_code == 202
    assert manager.wait(10)


def test_bad_requests(client):
    assert client.post("/api/runs", json={"plan": "nope"}).status_code == 404
    assert client.post("/api/runs", json={"plan": "../plans/water_run"}).status_code in (400, 404)
    r = client.post("/api/runs", json={"plan": "water_run", "faults": ["not_a_step:hang"], "ot2": "fake"})
    assert r.status_code == 400 and "not a step id" in r.json()["detail"]["message"]
    r = client.post("/api/runs", json={"plan": "water_run", "faults": ["ot2_run_protocol:hang"], "ot2": "sim"})
    assert r.status_code == 400 and "real simulator" in r.json()["detail"]["message"]
    assert client.post("/api/runs", json={"plan": "water_run", "arm": "robot"}).status_code == 422
    assert client.post("/api/runs/current/abort").status_code == 409


def test_injected_fault_shows_its_category(client, manager):
    r = client.post("/api/runs", json={"plan": "water_run", "arm": "fake", "ot2": "fake", "speed": 100,
                                       "faults": ["arm_ot2_to_reader:drop_plate"]})
    assert r.status_code == 202
    assert manager.wait(10)
    v = client.get("/api/runs/current").json()
    assert v["state"] == "FAILED" and v["failure_category"] == "PLATE_DROPPED"
    assert v["failed_step"] == "arm_ot2_to_reader" and v["faults"] == ["arm_ot2_to_reader:drop_plate"]
    step = next(s for s in v["steps"] if s["id"] == "arm_ot2_to_reader")
    assert step["status"] == "failed"
    assert next(s for s in v["steps"] if s["id"] == "reader_read")["status"] == "skipped"


def test_history_and_replay_from_log(client, manager, tmp_path):
    client.post("/api/runs", json={"plan": "water_run", "arm": "fake", "ot2": "fake", "speed": 100})
    manager.wait(10)
    client.post("/api/runs", json={"plan": "water_run", "arm": "fake", "ot2": "fake", "speed": 100,
                                   "faults": ["reader_read:error"]})
    manager.wait(10)
    (manager.runs_dir / "junk.jsonl").write_text("not json\n", encoding="utf-8")
    hist = client.get("/api/runs").json()
    outcomes = sorted(h["outcome"] for h in hist)
    assert outcomes == ["CORRUPT", "DONE", "DRIVER_ERROR"]
    failed = next(h for h in hist if h["outcome"] == "DRIVER_ERROR")
    assert failed["scenario"] == "reader_read:error" and failed["failed_step"] == "reader_read"

    # a fresh server (no memory of the run) rebuilds the same view from the log file
    other = TestClient(create_app(RunManager(PlainBackend(), root=ROOT, runs_dir=manager.runs_dir)))
    v = other.get(f"/api/runs/{failed['run_id']}").json()
    assert v["failure_category"] == "DRIVER_ERROR" and v["failed_step"] == "reader_read"
    assert v["steps"][-1]["status"] == "skipped" and v["mode"] == "plain"
    assert other.get("/api/runs/20990101-000000-abcdef").status_code == 404
    assert other.get("/api/runs/..%2Fsecret").status_code == 404


def test_websocket_pushes_every_change_until_the_end(client, manager):
    with client.websocket_connect("/api/ws") as ws:
        hello = ws.receive_json()
        assert hello["type"] == "hello" and hello["mode"] == "plain" and hello["run"] is None
        client.post("/api/runs", json={"plan": "water_run", "arm": "fake", "ot2": "fake", "speed": 50,
                                       "faults": ["arm_ot2_to_reader:drop_plate"]})
        seen_steps, msgs = [], []
        while True:
            m = ws.receive_json()
            msgs.append(m)
            if m["type"] == "run_finished":
                break
            if m["run"]["current_step"] and m["run"]["current_step"] not in seen_steps:
                seen_steps.append(m["run"]["current_step"])
        assert seen_steps[:3] == ["preflight", "arm_hotel_to_ot2", "ot2_run_protocol"]
        assert msgs[-1]["run"]["failure_category"] == "PLATE_DROPPED"
        # the failure category is pushed with the run_failed line itself, not only at the end
        failed = next(m for m in msgs if m["type"] == "event" and m["event"] and m["event"]["event"] == "run_failed")
        assert failed["run"]["failure_category"] == "PLATE_DROPPED"


def test_live_view_matches_replayed_view(tmp_path, plan):
    drivers = make_fake_drivers(time_scale=0, faults=[Fault("reader_read", FaultKind.TRANSIENT, 1)])
    live = RunView("x", plan)
    orch = Orchestrator(plan.with_timing(retry_delay_s=0), drivers, runs_dir=tmp_path, on_event=live.apply)
    r = orch.run()
    replay = view_from_log(r.log_path, plan)
    a, b = live.to_dict(), replay.to_dict()
    for key in ("state", "steps", "machines", "failure_category", "qc"):
        assert a[key] == b[key], key
    read = next(s for s in a["steps"] if s["id"] == "reader_read")
    assert read["status"] == "ok" and read["attempts"] == 2  # one retry
    assert a["qc"]["passed"] is True


def test_abort_mid_move_with_the_mujoco_arm(client, manager):
    """The MuJoCo arm runs a move in well under a second of computer time, so to be sure
    the abort lands mid-move the arm is frozen halfway (a hang fault) with a 60 s timeout."""
    pytest.importorskip("mujoco")
    r = client.post("/api/runs", json={"plan": "water_run", "arm": "mujoco", "ot2": "fake",
                                       "faults": ["arm_hotel_to_ot2:hang"], "step_timeout_s": 60})
    assert r.status_code == 202
    wait_until(lambda: client.get("/api/runs/current").json()["current_step"] == "arm_hotel_to_ot2", 30)
    time.sleep(1.0)
    t0 = time.monotonic()
    client.post("/api/runs/current/abort")
    assert manager.wait(15)
    assert time.monotonic() - t0 < 10
    v = client.get("/api/runs/current").json()
    assert v["failure_category"] == "OPERATOR_ABORT" and v["failed_step"] == "arm_hotel_to_ot2"
    assert v["machines"]["arm"]["state"] == "ABORTED"
    assert v["machines"]["arm"]["holding_plate"] is True  # frozen mid-swing, plate in hand (simulated)
