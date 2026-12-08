"""Milestone 8 over ROS 2: `ros2 launch benchpilot_ros api.launch.py` starts the zone lock,
the workcell and the REST API in one go; runs are started and aborted over HTTP, as with curl.
Every number checked here is a simulation number.

Needs a built and sourced workspace (source ros2/env.sh).
"""

from __future__ import annotations

import json
import os
import random
import signal
import socket
import subprocess
import time
import urllib.error
import urllib.request
from pathlib import Path

import pytest

rclpy = pytest.importorskip("rclpy")
from ament_index_python.packages import PackageNotFoundError, get_package_share_directory  # noqa: E402

try:
    get_package_share_directory("benchpilot_ros")
except PackageNotFoundError:
    pytest.skip("benchpilot_ros is not built/sourced (colcon build, then source ros2/env.sh)",
                allow_module_level=True)

from test_workcell_runs import needs_ot2_sim  # noqa: E402

os.environ.setdefault("ROS_DOMAIN_ID", str(random.Random(os.getpid() + 1).randint(120, 200)))


def free_port() -> int:
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


class Api:
    def __init__(self, port: int) -> None:
        self.base = f"http://127.0.0.1:{port}"

    def call(self, method: str, path: str, body: dict | None = None) -> tuple[int, dict]:
        data = json.dumps(body).encode() if body is not None else None
        req = urllib.request.Request(self.base + path, data=data, method=method,
                                     headers={"Content-Type": "application/json"})
        try:
            with urllib.request.urlopen(req, timeout=30) as r:
                return r.status, json.loads(r.read())
        except urllib.error.HTTPError as e:
            return e.code, json.loads(e.read())

    def wait_finished(self, timeout: float = 120) -> dict:
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            code, v = self.call("GET", "/api/runs/current")
            if code == 200 and v["finished"]:
                return v
            time.sleep(0.2)
        raise AssertionError("run did not finish")


@pytest.fixture(scope="module")
def api(tmp_path_factory):
    tmp = tmp_path_factory.mktemp("api")
    port = free_port()
    proc = subprocess.Popen(["ros2", "launch", "benchpilot_ros", "api.launch.py", f"port:={port}",
                             f"runs_dir:={tmp / 'runs'}"], stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                            text=True, cwd=tmp, start_new_session=True)
    a = Api(port)
    end = time.monotonic() + 90
    while True:
        try:
            if a.call("GET", "/api/health")[1].get("mode") == "ros":
                break
        except (urllib.error.URLError, ConnectionError, OSError):
            pass
        if proc.poll() is not None or time.monotonic() > end:
            out = proc.stdout.read() if proc.stdout else ""
            raise AssertionError(f"API did not start:\n{out[-3000:]}")
        time.sleep(0.5)
    a.runs = tmp / "runs"
    yield a
    os.killpg(proc.pid, signal.SIGINT)
    try:
        proc.wait(30)
    except subprocess.TimeoutExpired:
        os.killpg(proc.pid, signal.SIGKILL)


def test_plans_listed_over_ros(api):
    code, plans = api.call("GET", "/api/plans")
    assert code == 200 and "water_run" in [p["id"] for p in plans]


def test_injected_fault_over_ros(api):
    code, v = api.call("POST", "/api/runs", {"plan": "water_run", "ot2": "fake", "step_timeout_s": 5,
                                             "faults": ["arm_ot2_to_reader:drop_plate"]})
    assert code == 202, v
    v = api.wait_finished()
    assert v["mode"] == "ros" and v["failure_category"] == "PLATE_DROPPED"
    assert v["failed_step"] == "arm_ot2_to_reader"
    log = next(api.runs.glob(f"{v['run_id']}.jsonl"))
    first = json.loads(log.read_text().splitlines()[0])
    assert first["transport"] == "ros2" and first["faults"] == ["arm_ot2_to_reader:drop_plate"]


def test_start_abort_and_a_fresh_bench_after(api):
    # the arm freezes mid-swing; the step timeout is 60 s, the abort must not wait for it
    code, v = api.call("POST", "/api/runs", {"plan": "water_run", "ot2": "fake", "step_timeout_s": 60,
                                             "faults": ["arm_ot2_to_reader:hang"]})
    assert code == 202, v
    end = time.monotonic() + 60
    while api.call("GET", "/api/runs/current")[1]["current_step"] != "arm_ot2_to_reader":
        assert time.monotonic() < end
        time.sleep(0.2)
    assert api.call("POST", "/api/runs", {"plan": "water_run"})[0] == 409  # one run at a time
    time.sleep(1)
    t0 = time.monotonic()
    code, a = api.call("POST", "/api/runs/current/abort")
    assert code == 202
    v = api.wait_finished(30)
    assert time.monotonic() - t0 < 15
    assert v["failure_category"] == "OPERATOR_ABORT" and v["failed_step"] == "arm_ot2_to_reader"
    assert v["machines"]["arm"]["state"] == "ABORTED"
    assert api.call("POST", "/api/runs/current/abort")[0] == 409

    # the next run starts on a fresh bench: the plate is back in the hotel, nobody holds the zone
    code, v = api.call("POST", "/api/runs", {"plan": "water_run", "ot2": "fake"})
    assert code == 202, v
    v = api.wait_finished()
    assert v["state"] == "DONE", v


def test_centrifuge_plan_done_over_ros(api):
    """Milestone 11: the mock centrifuge is one more machine on the workcell node, with its
    own action and services; the spin plan runs DONE over ROS (with the stand-in arm)."""
    code, v = api.call("POST", "/api/runs", {"plan": "water_spin_run", "arm": "fake", "ot2": "fake", "speed": 5})
    assert code == 202, v
    v = api.wait_finished()
    assert v["state"] == "DONE", v
    spin = next(s for s in v["steps"] if s["id"] == "centrifuge_spin")
    assert spin["status"] == "ok" and spin["sim_seconds"] == 70.0
    assert v["machines"]["centrifuge"]["state"] == "IDLE"


def test_centrifuge_bench_in_physics_over_ros_with_the_3d_view(api):
    """The centrifuge bench (picked automatically for the spin plan with the MuJoCo arm):
    the workcell builds it, the rotor spins in the physics, and the 3D view's frames come
    over /benchpilot/bench/motion into the run's recording, with the rotor's speed."""
    code, v = api.call("POST", "/api/runs", {"plan": "water_spin_run", "ot2": "fake"})
    assert code == 202, v
    assert v["options"]["setup"] == "centrifuge"
    v = api.wait_finished(180)
    assert v["state"] == "DONE", v
    spin = next(s for s in v["steps"] if s["id"] == "centrifuge_spin")
    assert spin["status"] == "ok" and spin["sim_seconds"] > 70.0  # ramps, 60 s at speed, then indexing
    code, motion = api.call("GET", f"/api/runs/{v['run_id']}/motion")
    assert code == 200 and motion["setup"] == "centrifuge" and len(motion["frames"]) > 100
    assert max(motion["rpm"]) == pytest.approx(1000, abs=5)


@needs_ot2_sim
def test_water_run_done_with_opentrons_simulator_over_ros(api):
    code, v = api.call("POST", "/api/runs", {"plan": "water_run"})
    assert code == 202, v
    v = api.wait_finished(180)
    assert v["state"] == "DONE" and v["qc"]["passed"] is True
    # simulated s per arm move (milestone 12 adds the "beside" step; the last move starts from
    # the reader's tray, which has just slid the plate back out, so it varies a little)
    assert [s["sim_seconds"] for s in v["steps"] if s["sim_seconds"]] == pytest.approx([15.96, 13.95, 13.9], abs=0.15)
    code, hist = api.call("GET", "/api/runs")
    assert hist[0]["run_id"] == v["run_id"] and hist[0]["outcome"] == "DONE"
