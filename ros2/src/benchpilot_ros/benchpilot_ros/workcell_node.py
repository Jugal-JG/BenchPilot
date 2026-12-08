"""workcell: BenchPilot's simulated bench as a ROS 2 node (Python, rclpy).

It runs the same machine drivers as `python -m benchpilot run` (the SO-101 arm in
MuJoCo physics, Opentrons' OT-2 simulator, the mock reader), unchanged, and
gives each machine standard ROS 2 interfaces instead of Python calls:

  /benchpilot/<machine>/execute    action   benchpilot_interfaces/action/MachineCommand
                                            feedback ~5 times a second; cancel = abort the machine
  /benchpilot/<machine>/connect    service  benchpilot_interfaces/srv/Trigger
  /benchpilot/<machine>/status     service  benchpilot_interfaces/srv/Trigger   (json = driver status)
  /benchpilot/<machine>/abort      service  benchpilot_interfaces/srv/Trigger
  /benchpilot/<machine>/info       service  benchpilot_interfaces/srv/Trigger   (actions it knows)
  /benchpilot/<machine>/validate   service  benchpilot_interfaces/srv/Validate  (preflight dry run)
  /benchpilot/workcell/summary     service  benchpilot_interfaces/srv/Trigger   (what the physics saw)
  /benchpilot/workcell/info        service  benchpilot_interfaces/srv/Trigger   (machines, arm/ot2 kind, faults)
  /benchpilot/workcell/configure   service  benchpilot_interfaces/srv/Configure (fresh bench for the next run;
                                            the REST API calls it before every run it starts)
  /benchpilot/bench/motion         topic    std_msgs/String, JSON: the MuJoCo bench's moving parts for the
                                            dashboard's 3D view ({"kind": "frame", ...} ~30 per simulated
                                            second, {"kind": "wells", ...} when the plate is filled)

<machine> is arm, ot2 or reader. The OT-2 zone lock is not kept here: the arm
and the OT-2 take and give back the zone through the C++ zone_lock_server
(see ros_zone.py).

Why one node for all three machines: they share one simulated bench (where the
plate is, whether the reader tray is open, how much liquid is in each well).
Splitting them into separate processes would mean rewriting that shared state,
which this milestone deliberately does not touch.

Parameters: arm (mujoco|fake), ot2 (sim|fake), faults ("STEP:KIND[,...]"),
base_dir (folder the plan's protocol paths are relative to), ot2_python (the
Python 3.11 that runs Opentrons' simulator), speed (fake machines only),
setup (standard|centrifuge: the MuJoCo bench; centrifuge puts the centrifuge in
the physics), arm_speed (the MuJoCo arm's pace as a multiple of real time; 0 =
as fast as it can).

ALL NUMBERS ARE SIMULATION NUMBERS.
"""

from __future__ import annotations

import json
import threading
import time
from pathlib import Path
import traceback
from typing import Any, Callable

import rclpy
from benchpilot_interfaces.action import MachineCommand
from benchpilot_interfaces.srv import Configure, Trigger, Validate
from std_msgs.msg import String
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node

import benchpilot
from benchpilot.drivers import Command, Driver, make_drivers
from benchpilot.faults import parse_fault

from ._spin import to_json
from .ros_zone import RosZoneLock

FEEDBACK_PERIOD_S = 0.2


def peek_status(driver: Driver) -> dict[str, Any]:
    """The driver's state for action feedback, read WITHOUT calling status():
    status() may use up an injected status_glitch fault, and feedback must not
    change what the orchestrator later sees."""
    state = getattr(driver, "_state", None)
    holding = getattr(driver, "holding_plate", None)
    if holding is None:
        holding = getattr(driver, "_holding", False)
    return {"state": getattr(state, "value", str(state)), "detail": str(getattr(driver, "_detail", "")),
            "holding_plate": bool(holding)}


class WorkcellNode(Node):
    def __init__(self) -> None:
        super().__init__("workcell")
        self.arm_kind = self.declare_parameter("arm", "mujoco").value
        self.ot2_kind = self.declare_parameter("ot2", "sim").value
        faults_text = self.declare_parameter("faults", "").value
        # "" = the BenchPilot folder (where .venv-ros finds the benchpilot package)
        self.base_dir = self.declare_parameter("base_dir", "").value or str(Path(benchpilot.__file__).resolve().parents[1])
        self.ot2_python = self.declare_parameter("ot2_python", "").value or None
        self.speed = float(self.declare_parameter("speed", 1.0).value)
        self.setup = self.declare_parameter("setup", "standard").value
        self.arm_speed = float(self.declare_parameter("arm_speed", 0.0).value) or None
        self.motion_pub = self.create_publisher(String, "/benchpilot/bench/motion", 100)

        self.faults = [parse_fault(f.strip()) for f in faults_text.split(",") if f.strip()]
        self.zone: RosZoneLock | None = None
        self._config_lock = threading.Lock()
        self._busy = 0  # action goals executing right now (configure is refused while > 0)
        self._build()
        # Set by the abort service; tells a cancel that arrives right after it that
        # the machine is already stopped (so it isn't aborted twice).
        self._aborted = {name: threading.Event() for name in self.drivers}

        # Every call looks the driver up by name when it runs (not when the service was made),
        # so configure can swap in fresh machines between runs.
        group = ReentrantCallbackGroup()
        self._servers = []
        for name in self.drivers:
            ns = f"/benchpilot/{name}"
            self._servers.append(ActionServer(
                self, MachineCommand, f"{ns}/execute",
                execute_callback=self._executor_for(name),
                goal_callback=lambda _goal: GoalResponse.ACCEPT,
                cancel_callback=self._canceller_for(name),
                callback_group=group))
            self.create_service(Trigger, f"{ns}/connect", self._trigger(name, lambda n=name: self.drivers[n].connect()),
                                callback_group=group)
            self.create_service(Trigger, f"{ns}/abort", self._abort_service(name), callback_group=group)
            self.create_service(Trigger, f"{ns}/status",
                                self._trigger(name, lambda n=name: self.drivers[n].status().model_dump(mode="json")),
                                callback_group=group)
            self.create_service(Trigger, f"{ns}/info", self._trigger(name, lambda n=name: {
                "supported_actions": sorted(self.drivers[n].supported_actions),
                "retry_safe_actions": sorted(self.drivers[n].retry_safe_actions),
                "driver": type(self.drivers[n]).__name__,
            }), callback_group=group)
            self.create_service(Validate, f"{ns}/validate", self._validator_for(name), callback_group=group)
        self.create_service(Trigger, "/benchpilot/workcell/summary", self._trigger("workcell", self.summary),
                            callback_group=group)
        self.create_service(Trigger, "/benchpilot/workcell/info", self._trigger("workcell", self.info),
                            callback_group=group)
        self.create_service(Configure, "/benchpilot/workcell/configure", self._configure, callback_group=group)
        faults_note = ", ".join(map(str, self.faults)) or "none"
        self.get_logger().info(f"workcell ready: arm={self.arm_kind} ot2={self.ot2_kind} injected faults: {faults_note}"
                               " (every number is a simulation number)")

    def _build(self) -> None:
        """Fresh machines on a fresh simulated bench, with the current arm/ot2/faults."""
        self.drivers = make_drivers(ot2=self.ot2_kind, arm=self.arm_kind, base_dir=self.base_dir,
                                    time_scale=1.0 / self.speed, faults=self.faults, ot2_python=self.ot2_python,
                                    setup=self.setup if self.arm_kind == "mujoco" else "standard",
                                    arm_speed=self.arm_speed)
        self.world = self.drivers["arm"].world
        arm = self.drivers["arm"]
        if callable(getattr(arm, "watch", None)):  # the MuJoCo arm: the dashboard's 3D view
            arm.watch(self._publish_motion)
        # The one change to the simulated bench: the zone lock lives in the C++ node now.
        if self.zone is None:
            self.zone = RosZoneLock(self, name=self.world.zone.name)
        self.world.zone = self.zone

    def _publish_motion(self, msg: dict[str, Any]) -> None:
        self.motion_pub.publish(String(data=json.dumps(msg, separators=(",", ":"))))

    def info(self) -> dict[str, Any]:
        return {"machines": sorted(self.drivers), "arm": self.arm_kind, "ot2": self.ot2_kind,
                "faults": [str(f) for f in self.faults], "speed": self.speed, "setup": self.setup,
                "arm_speed": self.arm_speed, "simulated": True}

    def _configure(self, req, res):
        """New machines for the next run (the REST API calls this before each run)."""
        try:
            cfg = json.loads(req.json) if req.json else {}
            arm, ot2 = cfg.get("arm", self.arm_kind), cfg.get("ot2", self.ot2_kind)
            if arm not in ("mujoco", "fake") or ot2 not in ("sim", "fake"):
                raise ValueError(f"arm must be mujoco or fake and ot2 sim or fake (got {arm}, {ot2})")
            faults = [parse_fault(str(f)) for f in cfg.get("faults", [])]
            speed = float(cfg.get("speed", self.speed))
            if not speed > 0:
                raise ValueError("speed must be more than 0")
            setup = cfg.get("setup", self.setup)
            if setup not in ("standard", "centrifuge"):
                raise ValueError(f"setup must be standard or centrifuge (got {setup})")
            arm_speed = cfg.get("arm_speed", self.arm_speed)
            arm_speed = float(arm_speed) if arm_speed else None
            if arm_speed is not None and not arm_speed > 0:
                raise ValueError("arm_speed must be more than 0 (or left out)")
            with self._config_lock:
                if self._busy:
                    raise RuntimeError("a step is still running on the workcell; abort the run first")
                old = getattr(self, "drivers", {})
                for d in old.values():  # stop anything left over (e.g. an aborted run's OT-2 process)
                    try:
                        d.abort()
                    except Exception:
                        pass
                if old.get("arm") is not None and callable(getattr(old["arm"], "watch", None)):
                    old["arm"].watch(None)  # the old bench's frames stop here
                self.arm_kind, self.ot2_kind, self.faults, self.speed = arm, ot2, faults, speed
                self.setup, self.arm_speed = setup, arm_speed
                self._build()
                # A run that was aborted may have left the zone taken; nobody is on the new bench.
                for owner in ("arm", "ot2"):
                    self.zone.release(owner)
                for ev in self._aborted.values():
                    ev.clear()
            self.get_logger().info(f"workcell configured for a new run: arm={arm} ot2={ot2} setup={setup} "
                                   f"faults: {', '.join(map(str, faults)) or 'none'}")
            res.ok, res.json = True, to_json(self.info())
        except Exception as exc:
            res.ok, res.error_type, res.message = False, type(exc).__name__, str(exc)
        return res

    # --- action: execute one step ------------------------------------------------------

    def _executor_for(self, name: str) -> Callable:
        def execute(goal_handle) -> MachineCommand.Result:
            with self._config_lock:
                self._busy += 1
                driver = self.drivers[name]
            try:
                return run(goal_handle, driver)
            finally:
                with self._config_lock:
                    self._busy -= 1

        def run(goal_handle, driver: Driver) -> MachineCommand.Result:
            g = goal_handle.request
            self._aborted[name].clear()
            cmd = Command(step_id=g.step_id, action=g.action, params=_loads(g.params_json))
            box: dict[str, Any] = {}

            def work() -> None:
                try:
                    box["result"] = driver.execute(cmd, g.timeout_s)
                except BaseException as exc:  # sent back to the scheduler, which raises it again
                    box["exc"] = exc

            worker = threading.Thread(target=work, name=f"{name}-{g.step_id}", daemon=True)
            t0 = time.monotonic()
            worker.start()
            feedback = MachineCommand.Feedback()
            while worker.is_alive():
                worker.join(FEEDBACK_PERIOD_S)
                s = peek_status(driver)
                feedback.state, feedback.detail, feedback.holding_plate = s["state"], s["detail"], s["holding_plate"]
                feedback.elapsed_s = time.monotonic() - t0
                goal_handle.publish_feedback(feedback)

            out = MachineCommand.Result()
            if "exc" in box:
                exc = box["exc"]
                out.ok, out.exception_type, out.exception_message = False, type(exc).__name__, str(exc)
                out.message = f"{type(exc).__name__}: {exc}"
            else:
                r = box["result"]
                out.ok, out.message, out.error_code = r.ok, r.message, r.error_code or ""
                out.retryable, out.data_json = r.retryable, to_json(r.data)
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
            elif out.ok:
                goal_handle.succeed()
            else:
                goal_handle.abort()
            return out

        return execute

    def _canceller_for(self, name: str) -> Callable:
        def cancel(_goal_handle) -> CancelResponse:
            driver = self.drivers[name]
            # Cancelling a goal stops the machine. If the scheduler already sent abort
            # (it does that first, so a hung abort is caught by its time limit), don't repeat it.
            if self._aborted[name].is_set():
                return CancelResponse.ACCEPT
            try:
                driver.abort()
            except Exception as exc:
                self.get_logger().error(f"{name}: abort on cancel failed: {type(exc).__name__}: {exc}")
                return CancelResponse.REJECT
            return CancelResponse.ACCEPT

        return cancel

    # --- services ------------------------------------------------------------------------

    def _abort_service(self, name: str) -> Callable:
        def call() -> dict:
            self._aborted[name].set()
            self.drivers[name].abort()  # may raise (machine disconnected) or never return (abort_hang fault)
            return {}

        return self._trigger(name, call)

    def _trigger(self, name: str, fn: Callable[[], Any]) -> Callable:
        def handle(_req, res):
            try:
                value = fn()
                res.ok, res.json = True, to_json(value if value is not None else {})
            except Exception as exc:
                res.ok, res.error_type, res.message = False, type(exc).__name__, str(exc)
                if not isinstance(exc, (ConnectionError, RuntimeError, ValueError)):
                    self.get_logger().error(f"{name}: {traceback.format_exc()}")
            return res

        return handle

    def _validator_for(self, name: str) -> Callable:
        def handle(req, res):
            try:
                r = self.drivers[name].validate(Command(step_id=req.step_id, action=req.action, params=_loads(req.params_json)))
                res.ok, res.result_json = True, r.model_dump_json()
            except Exception as exc:
                res.ok, res.error_type, res.message = False, type(exc).__name__, str(exc)
            return res

        return handle

    def summary(self) -> dict[str, Any]:
        """What the physics saw, for the scheduler's end-of-run lines (simulation numbers)."""
        arm = self.drivers["arm"]
        bench = getattr(arm, "bench", None)
        out: dict[str, Any] = {"plate_orchestrator": self.world.plate_location, "zone_holder": self.zone.holder,
                               "zone_service_calls": self.zone.calls, "zone_refusals": self.zone.refusals}
        if bench is not None:
            rep = bench.report
            out.update(moves=arm.moves, plate_physics=bench.plate_location(),
                       zone_inside_s=round(rep.zone_steps_inside * bench.dt, 3),
                       zone_violations=rep.zone_violations)
        return out


def _loads(text: str) -> dict[str, Any]:
    import json

    return json.loads(text) if text else {}


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = WorkcellNode()
    executor = MultiThreadedExecutor(num_threads=16)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
