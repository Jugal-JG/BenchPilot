"""End-to-end runs of plans/water_run.yaml through ROS 2: the C++ zone lock, the
workcell node and the scheduler, started by workcell.launch.py, exactly as a
person would start them. Every number checked here is a simulation number.

Needs a built and sourced workspace (source ros2/env.sh). The runs with
Opentrons' simulator also need BENCHPILOT_OT2_PYTHON (set by ros2/env.sh).
"""

from __future__ import annotations

import json
import os
import random
import shutil
import subprocess
import threading
import time
from pathlib import Path

import pytest

rclpy = pytest.importorskip("rclpy")
from ament_index_python.packages import PackageNotFoundError, get_package_share_directory  # noqa: E402

import benchpilot  # noqa: E402
from benchpilot.batch import DEFAULT_MENU  # noqa: E402
from benchpilot.drivers import make_fake_drivers  # noqa: E402
from benchpilot.faults import parse_fault, predict_outcome  # noqa: E402
from benchpilot.plan import load_plan  # noqa: E402

try:
    get_package_share_directory("benchpilot_ros")
except PackageNotFoundError:
    pytest.skip("benchpilot_ros is not built/sourced (colcon build, then source ros2/env.sh)",
                allow_module_level=True)

ROOT = Path(benchpilot.__file__).resolve().parents[1]
PLAN = ROOT / "plans" / "water_run.yaml"
FAST = "3"  # seconds per step in the fault runs, like `batch` uses for the MuJoCo arm

# Keep these test runs off any other ROS 2 traffic on the machine.
os.environ.setdefault("ROS_DOMAIN_ID", str(random.Random(os.getpid()).randint(120, 200)))


def ot2_sim_available() -> bool:
    py = os.environ.get("BENCHPILOT_OT2_PYTHON")
    if py:
        return subprocess.run([py, "-I", "-c", "import opentrons"], capture_output=True).returncode == 0
    return subprocess.run(["python3", "-I", "-c", "import opentrons"], capture_output=True).returncode == 0


needs_ot2_sim = pytest.mark.skipif(not ot2_sim_available(),
                                   reason="Opentrons simulator not available (set BENCHPILOT_OT2_PYTHON)")


def launch(tmp_path: Path, *args: str, timeout: float = 240) -> tuple[str, list[dict]]:
    """ros2 launch the workcell with a plan; return the printed output and the run log."""
    runs = tmp_path / "runs"
    cmd = ["ros2", "launch", "benchpilot_ros", "workcell.launch.py", f"plan:={PLAN}", f"runs_dir:={runs}", *args]
    proc = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout, cwd=tmp_path)
    out = proc.stdout + proc.stderr
    logs = sorted(runs.glob("*.jsonl"))
    assert len(logs) == 1, f"expected one run log, found {len(logs)}\n{out[-3000:]}"
    records = [json.loads(line) for line in logs[0].read_text(encoding="utf-8").splitlines()]
    return out, records


def outcome(records: list[dict]) -> str:
    last = records[-1]
    if last["event"] == "run_done":
        return "DONE"
    assert last["event"] == "run_failed", last
    return last["failure_category"]


@needs_ot2_sim
def test_water_run_reaches_done_over_ros(tmp_path):
    out, records = launch(tmp_path)
    assert outcome(records) == "DONE", out[-3000:]
    assert records[0]["transport"] == "ros2" and records[0]["ot2"] == "sim" and records[0]["arm"] == "mujoco"
    qc = next(r for r in records if r["event"] == "qc_result")
    assert qc["passed"] is True
    assert "0 physics steps of that without the zone lock" in out
    assert "PLATE:  hotel (orchestrator), hotel (MuJoCo physics)" in out
    assert "6 action goals sent, 0 cancelled" in out
    # the arm and the OT-2 took turns through the C++ zone lock
    assert out.count("arm took ot2_zone") == 3 and out.count("ot2 took ot2_zone") == 1


@pytest.mark.parametrize("ot2", ["sim", "fake"])
def test_drop_plate_ends_plate_dropped(tmp_path, ot2):
    if ot2 == "sim" and not ot2_sim_available():
        pytest.skip("Opentrons simulator not available (set BENCHPILOT_OT2_PYTHON)")
    out, records = launch(tmp_path, f"ot2:={ot2}", "faults:=arm_ot2_to_reader:drop_plate")
    assert outcome(records) == "PLATE_DROPPED", out[-3000:]
    assert records[-1]["step_id"] == "arm_ot2_to_reader"
    assert "PLATE:  floor (orchestrator), floor (MuJoCo physics)" in out
    assert "0 physics steps of that without the zone lock" in out


SCENARIOS = sorted({(label, faults) for label, faults in DEFAULT_MENU if faults})


@pytest.mark.parametrize("label,faults", SCENARIOS, ids=[s[0] for s in SCENARIOS])
def test_fault_menu_ends_as_the_safety_rules_predict(tmp_path, label, faults):
    """Every fault scenario of the run report's batch menu, through ROS 2, ends the
    way the safety rules predict (MuJoCo arm, stand-in OT-2, 3 s step timeouts)."""
    plan = load_plan(PLAN).with_timing(timeout_s=float(FAST), retry_delay_s=0.0)
    fs = [parse_fault(f) for f in faults]
    retry_safe = {n: d.retry_safe_actions for n, d in make_fake_drivers().items()}
    expected = predict_outcome(plan, fs, retry_safe)
    out, records = launch(tmp_path, "ot2:=fake", f"faults:={','.join(faults)}", f"step_timeout:={FAST}",
                          "abort_timeout:=0.5", "quiet:=true")
    assert outcome(records) == (expected.value if expected else "DONE"), out[-3000:]
    assert records[0]["faults"] == list(faults)
    if any(f.kind.value == "hang" and f.target.startswith("arm_") for f in fs):
        assert "1 cancelled" in out, "a timed-out arm move must cancel its action goal"


def test_run_events_and_state_are_published(tmp_path):
    """A listener on /benchpilot/run_events gets every line of the run log, in order,
    and /benchpilot/run_state ends at DONE."""
    from benchpilot_interfaces.msg import RunEvent
    from std_msgs.msg import String

    from benchpilot_ros._spin import LATCHED, Spinner

    rclpy.init()
    node = rclpy.create_node("run_event_listener")
    got: list[RunEvent] = []
    states: list[str] = []
    node.create_subscription(RunEvent, "/benchpilot/run_events", got.append, 100)
    node.create_subscription(String, "/benchpilot/run_state", lambda m: states.append(m.data), LATCHED)
    spinner = Spinner(node)
    try:
        time.sleep(1.0)
        # wait_listeners: run_events isn't latched, so the run must not start before this
        # listener is discovered (on a slow CI runner the short fake run was over first)
        out, records = launch(tmp_path, "arm:=fake", "ot2:=fake", "speed:=20", "wait_listeners:=1")
        time.sleep(1.0)
    finally:
        spinner.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()
    assert outcome(records) == "DONE", out[-3000:]
    assert [m.event for m in got] == [r["event"] for r in records]
    assert all(m.run_id == records[0]["run_id"] for m in got)
    assert states[-1] == "DONE"
