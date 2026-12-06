"""RosDriver: a BenchPilot Driver whose machine is on the other end of ROS 2.

The orchestrator only knows the driver contract (connect, status, execute, abort,
validate), so it runs unchanged; each call becomes a ROS call to the workcell node:

  connect()          service  /benchpilot/<m>/connect
  status()           service  /benchpilot/<m>/status   (2 s limit; no answer -> DISCONNECTED)
  execute(cmd, t)    action   /benchpilot/<m>/execute  (the goal; feedback kept in .last_feedback)
  abort()            service  /benchpilot/<m>/abort, then cancels the running goal, if any
  validate(cmd)      service  /benchpilot/<m>/validate

Time limits stay where they were: the orchestrator runs every call in a helper
thread and stops waiting after the step's timeout_s, then calls abort(). That
abort is what cancels the goal. The abort service goes first so that a machine
whose abort hangs (the abort_hang fault) is still caught by the orchestrator's
own abort time limit, exactly as without ROS.

Exceptions come back as the same type when it is a built-in one, so a machine
that loses its connection still raises ConnectionError here.
"""

from __future__ import annotations

import json
import threading

from benchpilot_interfaces.action import MachineCommand
from benchpilot_interfaces.srv import Trigger, Validate
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node

from benchpilot.drivers.base import Command, Driver, DriverState, DriverStatus, Result

from ._spin import exception_from, wait_future

STATUS_TIMEOUT_S = 2.0
SERVICE_WAIT_S = 5.0


class RosDriver(Driver):
    def __init__(self, name: str, node: Node, *, info_timeout_s: float = 60.0) -> None:
        self.name = name
        self.node = node
        ns = f"/benchpilot/{name}"
        group = ReentrantCallbackGroup()
        self._action = ActionClient(node, MachineCommand, f"{ns}/execute", callback_group=group)
        self._srv = {call: node.create_client(Trigger, f"{ns}/{call}", callback_group=group)
                     for call in ("connect", "status", "abort", "info")}
        self._validate = node.create_client(Validate, f"{ns}/validate", callback_group=group)
        self._goal_lock = threading.Lock()
        self._goal = None  # the running goal's handle, while execute() waits for it
        self.last_feedback: MachineCommand.Feedback | None = None
        self.goals_sent = 0
        self.cancels_sent = 0
        info = self._trigger("info", info_timeout_s)
        self.supported_actions = frozenset(info["supported_actions"])
        self.retry_safe_actions = frozenset(info["retry_safe_actions"])
        self.remote_driver = info["driver"]

    # --- the contract -------------------------------------------------------------

    def connect(self) -> None:
        self._trigger("connect", None)

    def status(self) -> DriverStatus:
        try:
            return DriverStatus(**self._trigger("status", STATUS_TIMEOUT_S))
        except (TimeoutError, ConnectionError) as exc:
            return DriverStatus(name=self.name, state=DriverState.DISCONNECTED, detail=f"no answer over ROS 2: {exc}")

    def validate(self, cmd: Command) -> Result:
        if not self._validate.wait_for_service(timeout_sec=SERVICE_WAIT_S):
            raise ConnectionError(f"{self.name}: validate service not available")
        req = Validate.Request(step_id=cmd.step_id, action=cmd.action, params_json=json.dumps(cmd.params))
        res = wait_future(self._validate.call_async(req), None)
        if not res.ok:
            raise exception_from(res.error_type, res.message)
        return Result.model_validate_json(res.result_json)

    def execute(self, cmd: Command, timeout_s: float) -> Result:
        if not self._action.wait_for_server(timeout_sec=SERVICE_WAIT_S):
            raise ConnectionError(f"{self.name}: action server /benchpilot/{self.name}/execute not available")
        goal = MachineCommand.Goal(step_id=cmd.step_id, action=cmd.action, params_json=json.dumps(cmd.params),
                                   timeout_s=float(timeout_s))
        self.goals_sent += 1
        handle = wait_future(self._action.send_goal_async(goal, feedback_callback=self._on_feedback), SERVICE_WAIT_S)
        if not handle.accepted:
            raise ConnectionError(f"{self.name}: goal for step {cmd.step_id} was rejected")
        with self._goal_lock:
            self._goal = handle
        try:
            # No limit of our own: the orchestrator stops waiting after timeout_s and calls abort().
            out = wait_future(handle.get_result_async(), None).result
        finally:
            with self._goal_lock:
                if self._goal is handle:
                    self._goal = None
        if out.exception_type:
            raise exception_from(out.exception_type, out.exception_message)
        data = json.loads(out.data_json) if out.data_json else {}
        return Result(ok=out.ok, message=out.message, error_code=out.error_code or None,
                      retryable=out.retryable, data=data)

    def abort(self) -> None:
        self._trigger("abort", None)  # may raise ConnectionError, or never return (abort_hang)
        with self._goal_lock:
            handle = self._goal
        if handle is not None:
            self.cancels_sent += 1
            wait_future(handle.cancel_goal_async(), SERVICE_WAIT_S)

    # --- plumbing ----------------------------------------------------------------------

    def _on_feedback(self, msg) -> None:
        self.last_feedback = msg.feedback

    def _trigger(self, call: str, timeout_s: float | None) -> dict:
        client = self._srv[call]
        wait = SERVICE_WAIT_S if timeout_s is None else timeout_s
        if not client.wait_for_service(timeout_sec=wait):
            raise ConnectionError(f"{self.name}: service /benchpilot/{self.name}/{call} not available")
        res = wait_future(client.call_async(Trigger.Request()), timeout_s)
        if not res.ok:
            raise exception_from(res.error_type, res.message)
        return json.loads(res.json) if res.json else {}
