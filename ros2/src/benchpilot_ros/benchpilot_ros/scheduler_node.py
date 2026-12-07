"""scheduler: runs a BenchPilot plan over ROS 2 (Python, rclpy).

    ros2 run benchpilot_ros scheduler plans/water_run.yaml [--runs-dir runs] [--quiet]
                                      [--step-timeout S] [--abort-timeout S]

The same orchestrator as `python -m benchpilot run` (same state machine, same
retries, same safe stop, same .jsonl run log), but every machine is a RosDriver:
an action client and service client of the workcell node. It also publishes:

  /benchpilot/run_events   benchpilot_interfaces/msg/RunEvent   every log line, as it happens
  /benchpilot/run_state    std_msgs/String (latched)            IDLE, PREFLIGHT, RUNNING, SAFE_STOP, DONE, FAILED
  /benchpilot/faults       benchpilot_interfaces/msg/RunEvent   only the lines about something going wrong

Which machines, which faults: the workcell node decides (its parameters); the
scheduler reads them so the run log records them, and checks them against the plan.

Exit codes (same as `python -m benchpilot run`): 0 = DONE and QC passed (or no QC),
1 = FAILED, 2 = bad input, 3 = DONE but the plate failed its volume check.

ALL NUMBERS ARE SIMULATION NUMBERS.
"""

from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path
from typing import Any

import rclpy
from benchpilot_interfaces.msg import RunEvent
from rclpy.node import Node
from std_msgs.msg import String

from benchpilot.faults import parse_fault, validate_faults
from benchpilot.orchestrator import Orchestrator, RunState
from benchpilot.plan import load_plan

from ._spin import LATCHED, Spinner, to_json
from .ros_driver import RosDriver

#: Log events that mean something went wrong; they also go on /benchpilot/faults.
FAULT_EVENTS = {"step_failed", "step_timeout", "step_retry", "retry_refused", "preflight_failed",
                "abort_sent", "abort_timeout", "abort_error", "run_failed"}


class SchedulerNode(Node):
    def __init__(self, name: str = "benchpilot_scheduler") -> None:
        super().__init__(name)
        self.events_pub = self.create_publisher(RunEvent, "/benchpilot/run_events", 100)
        self.faults_pub = self.create_publisher(RunEvent, "/benchpilot/faults", LATCHED)
        self.state_pub = self.create_publisher(String, "/benchpilot/run_state", LATCHED)
        self.events_published = 0

    def wait_for_listeners(self, count: int, timeout_s: float) -> bool:
        """Wait until `count` subscribers on /benchpilot/run_events have been discovered.
        run_events is not latched, so a listener that is found only after the run has started
        misses the first lines (a short fake run can be over before discovery finishes)."""
        deadline = time.monotonic() + timeout_s
        while self.events_pub.get_subscription_count() < count:
            if time.monotonic() > deadline:
                return False
            time.sleep(0.05)
        return True

    def flush(self, timeout_s: float = 5.0) -> bool:
        """Wait until every listener has acknowledged every run event (RELIABLE QoS)."""
        from rclpy.duration import Duration

        ok = True
        for pub in (self.events_pub, self.faults_pub, self.state_pub):
            ok = pub.wait_for_all_acked(Duration(seconds=timeout_s)) and ok
        return ok

    def publish_record(self, record: dict[str, Any]) -> None:
        msg = RunEvent()
        msg.stamp = self.get_clock().now().to_msg()
        msg.run_id = str(record.get("run_id") or "")
        msg.event = str(record.get("event") or "")
        msg.state = str(record.get("state") or "")
        msg.step_id = str(record.get("step_id") or "")
        msg.json = to_json(record)
        self.events_pub.publish(msg)
        self.events_published += 1
        if msg.event in FAULT_EVENTS or (msg.event == "run_started" and record.get("faults")):
            self.faults_pub.publish(msg)
        if msg.event == "state_changed":
            self.state_pub.publish(String(data=str(record.get("to_state"))))


def _trigger_json(driver: RosDriver, path: str, timeout_s: float = 10.0) -> dict:
    from benchpilot_interfaces.srv import Trigger

    from ._spin import exception_from, wait_future

    client = driver.node.create_client(Trigger, path)
    if not client.wait_for_service(timeout_sec=timeout_s):
        raise ConnectionError(f"service {path} not available")
    res = wait_future(client.call_async(Trigger.Request()), timeout_s)
    if not res.ok:
        raise exception_from(res.error_type, res.message)
    return json.loads(res.json) if res.json else {}


def print_report(result, summary: dict[str, Any] | None) -> int:
    """The end-of-run lines of `python -m benchpilot run`, from what came back over ROS 2."""
    print()
    if result.state == RunState.DONE:
        print(f"RESULT: DONE in {result.duration_s:.2f} s of computer time (over ROS 2)")
    else:
        print(f"RESULT: FAILED  category={result.failure_category.value}  step={result.failed_step}")
        print(f"        {result.message}")
    for step_id, r in result.step_results.items():
        qc = r.data.get("qc")
        if qc:
            verdict = "PASS" if qc["passed"] else "FAIL"
            print(f"QC:     {verdict}  ({step_id}) {qc['wells_checked']} wells, expected {qc['expected_volume_ul']:g} uL "
                  f"+/- {qc['tolerance_pct']:g}%, measured mean {qc['mean_ul']} uL "
                  f"(min {qc['min_ul']}, max {qc['max_ul']}, CV {qc['cv_pct']}%), "
                  f"{len(qc['wells_out_of_tolerance'])} wells out of tolerance")
    if summary is None:
        print("PLATE:  (the workcell did not answer the summary request)")
    else:
        for mv in summary.get("moves", []):
            p = mv["placement"]
            frame = "Opentrons deck x/y" if p["nest"] == "ot2_slot_1" else "bench x/y"
            print(f"ARM:    {mv['plate_from']:>11} -> {mv['plate_at']:<11} off by {p['dist_mm']:.2f} mm "
                  f"({frame}: {p['dx_mm']:+.2f}, {p['dy_mm']:+.2f} mm), {mv['sim_seconds']:.1f} s simulated")
        if "zone_violations" in summary:
            print(f"ZONE:   arm inside the OT-2's space for {summary['zone_inside_s']:.1f} s simulated, "
                  f"{summary['zone_violations']} physics steps of that without the zone lock "
                  f"(lock held by the C++ zone_lock_server: {summary['zone_service_calls']} service calls, "
                  f"{summary['zone_refusals']} refused)")
            print(f"PLATE:  {summary['plate_orchestrator']} (orchestrator), {summary['plate_physics']} (MuJoCo physics)")
        else:
            print(f"PLATE:  {summary['plate_orchestrator']}")
    print(f"LOG:    {result.log_path}")
    if result.state != RunState.DONE:
        return 1
    return 3 if result.qc_passed is False else 0


def main(argv: list[str] | None = None) -> int:
    argv = sys.argv[1:] if argv is None else argv
    ros_args = rclpy.utilities.remove_ros_args(["scheduler", *argv])[1:]
    parser = argparse.ArgumentParser(prog="scheduler", description="Run a BenchPilot plan over ROS 2")
    parser.add_argument("plan", help="path to a plan YAML file, e.g. plans/water_run.yaml")
    parser.add_argument("--runs-dir", default="runs", help="where to write the .jsonl log (default: runs)")
    parser.add_argument("--wait-s", type=float, default=60.0, help="how long to wait for the workcell node")
    parser.add_argument("--quiet", action="store_true", help="only print the final result")
    parser.add_argument("--wait-listeners", type=int, default=0,
                        help="before starting, wait (up to --wait-s) until this many listeners on "
                             "/benchpilot/run_events are found, so they get every line (default 0: don't wait)")
    parser.add_argument("--step-timeout", type=float, default=None,
                        help="replace every step's timeout (seconds), like `batch` does, e.g. 3 so a hang "
                             "fault takes seconds; retry delays become 0. Default: the plan's own timeouts")
    parser.add_argument("--abort-timeout", type=float, default=5.0,
                        help="how long to wait for each machine's abort in a safe stop (default 5)")
    args = parser.parse_args(ros_args)

    plan = load_plan(Path(args.plan).resolve())
    if args.step_timeout:
        plan = plan.with_timing(timeout_s=args.step_timeout, retry_delay_s=0.0)
    rclpy.init(args=argv)
    node = SchedulerNode()
    spinner = Spinner(node, threads=8)
    try:
        print(f"BenchPilot over ROS 2: waiting for the workcell node (up to {args.wait_s:g} s)...", flush=True)
        try:
            drivers = {name: RosDriver(name, node, info_timeout_s=args.wait_s) for name in sorted(plan.machines)}
        except (ConnectionError, TimeoutError) as exc:
            print(f"error: the workcell did not answer: {exc}", file=sys.stderr)
            return 2
        info = _trigger_json(drivers[next(iter(drivers))], "/benchpilot/workcell/info")
        faults = [parse_fault(f) for f in info.get("faults", [])]
        try:
            validate_faults(plan, faults)
            ot2_targets = {"ot2"} | {s.id for s in plan.steps if s.machine == "ot2"}
            if info.get("ot2") == "sim" and any(f.target in ot2_targets for f in faults):
                raise ValueError("faults can't be injected into Opentrons' real simulator; use ot2:=fake for this fault")
        except ValueError as exc:
            print(f"error: {exc}", file=sys.stderr)
            return 2
        run_info = {"simulated": True, "faults": info.get("faults", []), "arm": info.get("arm"),
                    "ot2": info.get("ot2"), "transport": "ros2"}
        if args.step_timeout:
            run_info["step_timeout_s"] = args.step_timeout
        orch = Orchestrator(plan, drivers, runs_dir=args.runs_dir, echo=not args.quiet, run_info=run_info,
                            on_event=node.publish_record, abort_timeout_s=args.abort_timeout)
        print(f"BenchPilot: running plan '{plan.name}' ({len(plan.steps)} steps) over ROS 2, run_id={orch.run_id}")
        print(f"Machines: arm={info.get('arm')}, ot2={info.get('ot2')}, reader=mock (all in the workcell node); "
              "zone lock: C++ zone_lock_server")
        print("Every number below is a simulation number.")
        if faults:
            print("Injected faults: " + ", ".join(map(str, faults)))
        print(flush=True)
        if args.wait_listeners and not node.wait_for_listeners(args.wait_listeners, args.wait_s):
            print(f"warning: fewer than {args.wait_listeners} run_events listeners found after {args.wait_s:g} s; "
                  "starting anyway", file=sys.stderr, flush=True)
        result = orch.run()
        try:
            summary = _trigger_json(drivers["arm"], "/benchpilot/workcell/summary")
        except Exception:
            summary = None
        code = print_report(result, summary)
        goals = sum(d.goals_sent for d in drivers.values())
        cancels = sum(d.cancels_sent for d in drivers.values())
        print(f"ROS 2:  {goals} action goals sent, {cancels} cancelled, {node.events_published} run events published")
        sys.stdout.flush()
        node.flush()  # every listener has every run event before the node closes
        time.sleep(0.5)
        return code
    finally:
        spinner.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


def entry() -> None:
    sys.exit(main())


if __name__ == "__main__":
    entry()
