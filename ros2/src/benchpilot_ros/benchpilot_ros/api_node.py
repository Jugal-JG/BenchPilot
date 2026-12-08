"""api: BenchPilot's REST API and dashboard, running runs over ROS 2 (Python, rclpy).

    ros2 launch benchpilot_ros api.launch.py          # zone lock + workcell + this, one command
    then open http://localhost:8000 in a browser (on Windows too: WSL forwards localhost)

The same API as `python -m benchpilot serve` (the same RunManager, routes, one
run at a time, abort, history, WebSocket), with one difference: the machines are
the workcell node's ROS 2 actions and services, reached through RosDriver, exactly
as the scheduler reaches them. Before each run the API asks the workcell for a
fresh bench with the options the person chose (/benchpilot/workcell/configure),
so faults can be picked per run from the dashboard.

Like the scheduler, it publishes every run's log lines on /benchpilot/run_events,
the run state on /benchpilot/run_state and fault lines on /benchpilot/faults.
The dashboard's 3D view gets the MuJoCo bench's moving parts from the workcell's
/benchpilot/bench/motion topic.

ALL NUMBERS ARE SIMULATION NUMBERS.
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import rclpy
from benchpilot_interfaces.srv import Configure
from std_msgs.msg import String

from benchpilot.api.runner import RunManager, RunOptions
from benchpilot.api.serve import ROOT, build_app, load_local_env, serve
from benchpilot.drivers import Driver
from benchpilot.plan import Plan

from ._spin import Spinner, exception_from, wait_future
from .ros_driver import RosDriver
from .scheduler_node import SchedulerNode

CONFIGURE_TIMEOUT_S = 60.0  # building the MuJoCo bench takes a second or two


class RosBackend:
    """Drivers for a run = RosDrivers for the workcell node's machines."""

    mode = "ros"

    def __init__(self, node: SchedulerNode, wait_s: float = 60.0) -> None:
        self.node = node
        self.wait_s = wait_s
        self._configure = node.create_client(Configure, "/benchpilot/workcell/configure")
        self._drivers: dict[str, RosDriver] = {}

    def make_drivers(self, plan: Plan, opts: RunOptions, base_dir: Path) -> dict[str, Driver]:
        if not self._configure.wait_for_service(timeout_sec=self.wait_s):
            raise ConnectionError("the workcell node is not answering (/benchpilot/workcell/configure)")
        req = Configure.Request(json=json.dumps({"arm": opts.arm, "ot2": opts.ot2, "faults": opts.faults,
                                                 "speed": opts.speed, "arm_speed": opts.arm_speed,
                                                 "setup": opts.setup if opts.setup != "auto" else "standard"}))
        res = wait_future(self._configure.call_async(req), CONFIGURE_TIMEOUT_S)
        if not res.ok:
            exc = exception_from(res.error_type, res.message)
            raise ValueError(f"the workcell refused the new run: {exc}")
        machines = set(json.loads(res.json).get("machines", []))
        missing = sorted(plan.machines - machines)
        if missing:
            raise ValueError(f"the workcell has no machine(s) {', '.join(missing)}")
        for name in sorted(plan.machines):
            if name not in self._drivers:
                self._drivers[name] = RosDriver(name, self.node, info_timeout_s=self.wait_s)
        return {name: self._drivers[name] for name in sorted(plan.machines)}


def _push_motion(manager: RunManager, msg: String) -> None:
    """A frame of the 3D view from the workcell: on to the dashboard (and the run's recording)."""
    try:
        manager.push_motion(json.loads(msg.data))
    except (ValueError, TypeError):
        pass  # a garbled frame is skipped; the run never depends on the 3D view


def main(argv: list[str] | None = None) -> int:
    argv = sys.argv[1:] if argv is None else argv
    ros_args = rclpy.utilities.remove_ros_args(["api", *argv])[1:]
    parser = argparse.ArgumentParser(prog="api", description="BenchPilot REST API + dashboard over ROS 2")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8000)
    parser.add_argument("--root", default=str(ROOT), help="the BenchPilot folder (plans/, dashboard/)")
    parser.add_argument("--runs-dir", default=None, help="where run logs go (default: runs/ in the BenchPilot folder)")
    parser.add_argument("--dashboard", default=None, help="the built dashboard (default: <root>/dashboard/dist)")
    args = parser.parse_args(ros_args)
    load_local_env(args.root)  # <root>/.env: the plan assistant's model and key; real env vars win

    rclpy.init(args=argv)
    node = SchedulerNode("benchpilot_api")
    spinner = Spinner(node, threads=8)
    try:
        # Every log line of every run also goes out on the topics the scheduler uses.
        manager = RunManager(RosBackend(node), root=args.root, runs_dir=args.runs_dir,
                             on_record=node.publish_record)
        node.create_subscription(String, "/benchpilot/bench/motion", lambda msg: _push_motion(manager, msg), 100)
        dashboard = args.dashboard or str(Path(args.root) / "dashboard" / "dist")
        node.get_logger().info(f"REST API over ROS 2 on http://{args.host}:{args.port}")
        return serve(build_app(manager, dashboard), manager, args.host, args.port)
    finally:
        spinner.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


def entry() -> None:
    sys.exit(main())


if __name__ == "__main__":
    entry()
