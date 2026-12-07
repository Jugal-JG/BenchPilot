"""The orchestrator: runs a plan step by step and stops safely when anything goes wrong.

State machine (the only moves allowed):

    IDLE -> PREFLIGHT -> RUNNING -> DONE
                |            |
                +------------+--> SAFE_STOP -> FAILED (with a failure category)

Guarantees:
  * A run never hangs. Every call into a driver runs in a helper thread and
    the orchestrator waits a bounded time. If time runs out it stops
    waiting, tells every machine to abort, and fails the run.
  * A run can be aborted from another thread (the REST API's abort route):
    request_abort() makes the orchestrator stop waiting at once and go through
    the same safe stop as a timeout, with the category OPERATOR_ABORT.
  * Only safe steps are retried: a "try again" failure is retried only if
    the action is retry-safe for that machine (e.g. a plate read), the step
    allows retries, and the machine is not holding a plate. Moves are never
    repeated automatically.
"""

from __future__ import annotations

import threading
import time
from enum import Enum
from pathlib import Path
from typing import Any, Callable, TypeVar

from pydantic import BaseModel

from .drivers.base import Command, Driver, DriverStatus, Result
from .faults import FailureCategory
from .plan import Plan, Step
from .runlog import RunLogger, new_run_id

T = TypeVar("T")

__all__ = ["Orchestrator", "RunState", "RunResult", "FailureCategory", "IllegalTransition", "OperatorAbort",
           "call_with_timeout"]


class RunState(str, Enum):
    IDLE = "IDLE"
    PREFLIGHT = "PREFLIGHT"
    RUNNING = "RUNNING"
    SAFE_STOP = "SAFE_STOP"
    DONE = "DONE"
    FAILED = "FAILED"


ALLOWED_TRANSITIONS: dict[RunState, set[RunState]] = {
    RunState.IDLE: {RunState.PREFLIGHT},
    RunState.PREFLIGHT: {RunState.RUNNING, RunState.SAFE_STOP},
    RunState.RUNNING: {RunState.DONE, RunState.SAFE_STOP},
    RunState.SAFE_STOP: {RunState.FAILED},
    RunState.DONE: set(),
    RunState.FAILED: set(),
}

# Error codes a driver can report that map to their own failure category.
ERROR_CODE_CATEGORIES = {
    "PLATE_DROPPED": FailureCategory.PLATE_DROPPED,
    "PLATE_SLIPPED": FailureCategory.PLATE_DROPPED,  # milestone 12: the grip check caught the plate slipping
    "DISCONNECTED": FailureCategory.DISCONNECTED,
}


class IllegalTransition(RuntimeError):
    pass


class StepFailure(Exception):
    def __init__(self, category: FailureCategory, step_id: str | None, message: str) -> None:
        super().__init__(message)
        self.category = category
        self.step_id = step_id
        self.message = message


class CallTimeout(Exception):
    pass


class OperatorAbort(BaseException):
    """Raised inside a run when someone asked for an abort (request_abort()).

    A BaseException, like KeyboardInterrupt, so the `except Exception` blocks
    that turn a driver's crash into a failure category don't swallow it."""


class RunResult(BaseModel):
    run_id: str
    plan_name: str
    state: RunState
    failure_category: FailureCategory | None = None
    failed_step: str | None = None
    message: str = ""
    duration_s: float
    log_path: Path
    step_results: dict[str, Result] = {}
    #: True/False if any step reported a quality check (the reader's volume check); else None.
    qc_passed: bool | None = None


def call_with_timeout(fn: Callable[[], T], timeout_s: float, cancel: threading.Event | None = None) -> T:
    """Run fn() in a daemon thread; give up after timeout_s.

    If `cancel` is given and gets set while we wait, stop waiting at once and
    raise OperatorAbort (the caller then aborts the machine, as after a timeout).

    If fn() is stuck we cannot kill the thread, but because it is a daemon
    thread it will not keep the program alive, and we simply stop waiting.
    We wait in short slices so Ctrl+C still works on Windows.
    """
    box: dict[str, Any] = {}

    def target() -> None:
        try:
            box["value"] = fn()
        except BaseException as exc:  # hand any error back to the caller
            box["error"] = exc

    worker = threading.Thread(target=target, daemon=True)
    worker.start()
    deadline = time.monotonic() + timeout_s
    while worker.is_alive():
        if cancel is not None and cancel.is_set():
            raise OperatorAbort()
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            raise CallTimeout(f"no answer after {timeout_s:g}s")
        worker.join(min(remaining, 0.1))
    if "error" in box:
        raise box["error"]
    return box["value"]


class Orchestrator:
    def __init__(
        self,
        plan: Plan,
        drivers: dict[str, Driver],
        *,
        runs_dir: str | Path = "runs",
        run_id: str | None = None,
        abort_timeout_s: float = 5.0,
        echo: bool = False,
        run_info: dict[str, Any] | None = None,
        on_event: Callable[[dict[str, Any]], None] | None = None,
    ) -> None:
        self.plan = plan
        # Only the machines this plan uses: one that it doesn't name (e.g. the centrifuge in
        # the water run) is never connected, checked, aborted or reported on.
        self.drivers = {name: d for name, d in drivers.items() if name in plan.machines}
        self.runs_dir = Path(runs_dir)
        self.run_id = run_id or new_run_id()
        self.abort_timeout_s = abort_timeout_s
        self.echo = echo
        # Facts about this run's setup, written into the log's first line
        # (e.g. which faults were injected), so the run report can read them.
        self.run_info = dict(run_info or {})
        #: Called with every log record as it is written (the ROS 2 scheduler publishes them).
        self.on_event = on_event
        self.state = RunState.IDLE
        self.log: RunLogger | None = None
        self._abort = threading.Event()
        self._abort_reason = ""
        #: The step being checked or run right now (None before preflight and after the last step).
        self.current_step: str | None = None

    def max_run_seconds(self) -> float:
        """An upper bound on how long run() can take, from the plan's own limits.
        Tests use it to prove that no run hangs."""
        pre = self.plan.steps[0]
        preflight = len(self.plan.machines) * (pre.timeout_s + (pre.retries + 1) * (pre.timeout_s + pre.retry_delay_s))
        preflight += sum(s.timeout_s for s in self.plan.steps[1:])  # each step's dry-run check
        steps = sum((s.retries + 1) * (2 * s.timeout_s + s.retry_delay_s) for s in self.plan.steps[1:])
        safe_stop = len(self.drivers) * 2 * self.abort_timeout_s
        return preflight + steps + safe_stop

    # --- public -----------------------------------------------------------

    def request_abort(self, reason: str = "aborted by operator") -> bool:
        """Ask a running run to stop, from any thread. Returns False if the run
        already ended (nothing to abort). The run itself goes through the normal
        safe stop (every machine is told to abort) and ends FAILED, OPERATOR_ABORT."""
        if self.state in (RunState.DONE, RunState.FAILED, RunState.SAFE_STOP):
            return False
        self._abort_reason = reason
        self._abort.set()
        return True

    @property
    def abort_requested(self) -> bool:
        return self._abort.is_set()

    def run(self) -> RunResult:
        if self.state != RunState.IDLE:
            raise IllegalTransition("an Orchestrator object can only run once; make a new one")
        self.log = RunLogger(self.runs_dir, self.run_id, echo=self.echo,
                             listeners=[self.on_event] if self.on_event else None)
        started = time.monotonic()
        step_results: dict[str, Result] = {}
        self._event("run_started", plan=self.plan.name, steps=len(self.plan.steps), **self.run_info)
        try:
            self._transition(RunState.PREFLIGHT)
            self.current_step = self.plan.steps[0].id
            self._check_abort()  # (after PREFLIGHT: IDLE may only go to PREFLIGHT)
            self._preflight(self.plan.steps[0])

            self._check_abort()
            self._transition(RunState.RUNNING)
            for step in self.plan.steps[1:]:
                self.current_step = step.id
                self._check_abort()
                step_results[step.id] = self._run_step(step)
            self.current_step = None

            self._transition(RunState.DONE)
            total = time.monotonic() - started
            qc = self._qc_verdict(step_results)
            if qc is not None:
                self._event("qc_result", **qc)
            self._event("run_done", duration_s=total, qc_passed=None if qc is None else qc["passed"])
            return self._result(RunState.DONE, total, step_results)

        except StepFailure as failure:
            return self._safe_stop(failure, started, step_results)
        except OperatorAbort:
            self._event("abort_requested", step_id=self.current_step, reason=self._abort_reason)
            failure = StepFailure(FailureCategory.OPERATOR_ABORT, self.current_step, self._abort_reason)
            return self._safe_stop(failure, started, step_results)
        except KeyboardInterrupt:
            failure = StepFailure(FailureCategory.OPERATOR_ABORT, None, "interrupted by operator (Ctrl+C)")
            return self._safe_stop(failure, started, step_results)
        finally:
            self.log.close()

    # --- state machine ----------------------------------------------------

    def _transition(self, new: RunState) -> None:
        if new not in ALLOWED_TRANSITIONS[self.state]:
            raise IllegalTransition(f"{self.state.value} -> {new.value} is not allowed")
        old, self.state = self.state, new
        self._event("state_changed", from_state=old.value, to_state=new.value)

    # --- preflight --------------------------------------------------------

    def _preflight(self, step: Step) -> None:
        """Check everything before any machine moves."""
        t0 = time.monotonic()
        self._event("step_started", step_id=step.id, machine=step.machine, action=step.action)

        # 1. Every machine the plan uses must have a driver.
        missing = sorted(self.plan.machines - set(self.drivers))
        if missing:
            self._preflight_fail(step, t0, f"no driver for machine(s): {', '.join(missing)}")

        # 2. Every planned action must be one that machine supports, and
        #    retries may only be set on retry-safe actions.
        for s in self.plan.steps[1:]:
            driver = self.drivers[s.machine]
            if s.action not in driver.supported_actions:
                self._preflight_fail(step, t0, f"step '{s.id}': {s.machine} cannot do '{s.action}'")
            if s.retries and s.action not in driver.retry_safe_actions:
                self._preflight_fail(
                    step, t0, f"step '{s.id}': retries are not allowed, '{s.action}' is not a retry-safe action"
                )

        # 3. Connect each machine and confirm it reports ready and empty-handed.
        for name in sorted(self.plan.machines):
            status = self._connect_and_check(step, t0, name)
            self._event("machine_ready", step_id=step.id, machine=name, detail=status.detail)

        # 4. Let each machine dry-run check its own steps (e.g. the OT-2 simulates
        #    its protocol). Each check gets the checked step's own timeout.
        for s in self.plan.steps[1:]:
            driver = self.drivers[s.machine]
            cmd = Command(step_id=s.id, action=s.action, params=s.params)
            try:
                check = call_with_timeout(lambda d=driver, c=cmd: d.validate(c), s.timeout_s, self._abort)
            except CallTimeout:
                self._preflight_fail(step, t0, f"step '{s.id}': {s.machine} did not finish checking "
                                               f"it within {s.timeout_s:g}s")
            except Exception as exc:
                self._preflight_fail(step, t0, f"step '{s.id}': check crashed: {type(exc).__name__}: {exc}")
            if not check.ok:
                self._preflight_fail(step, t0, f"step '{s.id}': {check.message}")
            if check.data:
                self._event("step_checked", step_id=step.id, checked_step=s.id, machine=s.machine, data=check.data)

        self._event("step_ok", step_id=step.id, duration_s=time.monotonic() - t0)

    def _connect_and_check(self, step: Step, t0: float, name: str) -> DriverStatus:
        driver = self.drivers[name]
        try:
            call_with_timeout(driver.connect, step.timeout_s, self._abort)
        except CallTimeout:
            self._preflight_fail(step, t0, f"{name}: no answer to connect() within {step.timeout_s:g}s")
        except Exception as exc:
            self._preflight_fail(step, t0, f"{name}: connect failed: {type(exc).__name__}: {exc}")

        # status() is always safe to ask again: poll up to 1 + retries times.
        for poll in range(1, step.retries + 2):
            try:
                status = call_with_timeout(driver.status, step.timeout_s, self._abort)
            except CallTimeout:
                self._preflight_fail(step, t0, f"{name}: no answer to status() within {step.timeout_s:g}s")
            except Exception as exc:
                self._preflight_fail(step, t0, f"{name}: status() crashed: {type(exc).__name__}: {exc}")
            if status.ready:
                break
            if poll <= step.retries:
                self._event("status_retry", step_id=step.id, machine=name, attempt=poll,
                            seen=status.state.value, detail=status.detail)
                self._sleep(step.retry_delay_s)
        if not status.ready:
            self._preflight_fail(step, t0, f"{name} not ready after {step.retries + 1} checks: "
                                           f"{status.state.value} {status.detail}")
        if status.holding_plate:
            self._preflight_fail(step, t0, f"{name} is already holding a plate; clear it before starting")
        return status

    def _preflight_fail(self, step: Step, t0: float, message: str) -> None:
        self._event("step_failed", step_id=step.id, duration_s=time.monotonic() - t0, error=message)
        raise StepFailure(FailureCategory.PREFLIGHT_FAILED, step.id, message)

    # --- running steps ----------------------------------------------------

    def _run_step(self, step: Step) -> Result:
        driver = self.drivers[step.machine]
        cmd = Command(step_id=step.id, action=step.action, params=step.params)
        self._event("step_started", step_id=step.id, machine=step.machine, action=step.action, params=step.params)
        t_step = time.monotonic()
        attempt = 1
        while True:
            t0 = time.monotonic()
            try:
                result = call_with_timeout(lambda: driver.execute(cmd, step.timeout_s), step.timeout_s, self._abort)
            except CallTimeout:
                self._event("step_timeout", step_id=step.id, duration_s=time.monotonic() - t0,
                            attempt=attempt, timeout_s=step.timeout_s)
                raise StepFailure(FailureCategory.TIMEOUT, step.id,
                                  f"{step.machine}.{step.action} exceeded {step.timeout_s:g}s")
            except ConnectionError as exc:
                self._event("step_failed", step_id=step.id, duration_s=time.monotonic() - t0,
                            attempt=attempt, error=str(exc), error_code="DISCONNECTED")
                raise StepFailure(FailureCategory.DISCONNECTED, step.id, str(exc))
            except Exception as exc:
                msg = f"{type(exc).__name__}: {exc}"
                self._event("step_failed", step_id=step.id, duration_s=time.monotonic() - t0,
                            attempt=attempt, error=msg)
                raise StepFailure(FailureCategory.DRIVER_EXCEPTION, step.id, msg)

            if result.ok:
                self._event("step_ok", step_id=step.id, duration_s=time.monotonic() - t_step,
                            attempts=attempt, data=result.data)
                return result

            if result.retryable:
                refusal = self._why_not_retry(step, driver, attempt)
                if refusal is None:
                    self._event("step_retry", step_id=step.id, duration_s=time.monotonic() - t0, attempt=attempt,
                                error=result.message, next_try_in_s=step.retry_delay_s)
                    self._sleep(step.retry_delay_s)
                    attempt += 1
                    continue
                self._event("retry_refused", step_id=step.id, attempt=attempt, reason=refusal)

            self._event("step_failed", step_id=step.id, duration_s=time.monotonic() - t0, attempt=attempt,
                        error=result.message, error_code=result.error_code)
            category = ERROR_CODE_CATEGORIES.get(result.error_code or "", FailureCategory.DRIVER_ERROR)
            raise StepFailure(category, step.id, result.message)

    def _why_not_retry(self, step: Step, driver: Driver, attempt: int) -> str | None:
        """None means a retry is safe. Otherwise, the reason it is not."""
        if step.action not in driver.retry_safe_actions:
            return f"'{step.action}' is not a retry-safe action on {step.machine}"
        if attempt > step.retries:
            return f"retry limit reached ({step.retries})"
        try:
            status = call_with_timeout(driver.status, step.timeout_s, self._abort)
        except Exception:
            return "could not confirm machine status"
        if status.holding_plate:
            return f"{step.machine} is holding a plate"
        return None

    # --- safe stop --------------------------------------------------------

    def _safe_stop(self, failure: StepFailure, started: float, step_results: dict[str, Result]) -> RunResult:
        """Tell every machine to stop, record where things are, mark the run FAILED.
        Never raises, never hangs: every call is time-limited."""
        self._transition(RunState.SAFE_STOP)
        for name, driver in self.drivers.items():
            t0 = time.monotonic()
            try:
                call_with_timeout(driver.abort, self.abort_timeout_s)
                self._event("abort_sent", machine=name, duration_s=time.monotonic() - t0)
            except CallTimeout:
                self._event("abort_timeout", machine=name, duration_s=time.monotonic() - t0)
            except Exception as exc:
                self._event("abort_error", machine=name, error=f"{type(exc).__name__}: {exc}")
        for name, driver in self.drivers.items():
            try:
                s = call_with_timeout(driver.status, self.abort_timeout_s)
                self._event("status_after_abort", machine=name, machine_state=s.state.value,
                            holding_plate=s.holding_plate, detail=s.detail)
            except Exception as exc:
                self._event("status_after_abort", machine=name, machine_state="UNKNOWN",
                            error=f"{type(exc).__name__}: {exc}")
        self._transition(RunState.FAILED)
        total = time.monotonic() - started
        self._event("run_failed", step_id=failure.step_id, duration_s=total,
                    failure_category=failure.category.value, error=failure.message)
        return self._result(RunState.FAILED, total, step_results, failure)

    # --- helpers ----------------------------------------------------------

    def _check_abort(self) -> None:
        if self._abort.is_set():
            raise OperatorAbort()

    def _sleep(self, seconds: float) -> None:
        """time.sleep that an abort request cuts short."""
        if self._abort.wait(seconds):
            raise OperatorAbort()

    @staticmethod
    def _qc_verdict(step_results: dict[str, Result]) -> dict[str, Any] | None:
        """Combine every step's quality check (e.g. the reader's volume check).
        None if no step did one. A failed QC does not make the run FAILED: the
        machines did their job safely; it is the liquid result that is wrong."""
        checks = {sid: r.data["qc"] for sid, r in step_results.items() if isinstance(r.data.get("qc"), dict)}
        if not checks:
            return None
        return {"passed": all(c.get("passed") for c in checks.values()), "checks": checks}

    def _event(self, event: str, **fields: Any) -> None:
        assert self.log is not None
        self.log.event(event, state=self.state.value, **fields)

    def _result(
        self,
        state: RunState,
        duration: float,
        step_results: dict[str, Result],
        failure: StepFailure | None = None,
    ) -> RunResult:
        qc = self._qc_verdict(step_results) if state == RunState.DONE else None
        return RunResult(
            qc_passed=None if qc is None else qc["passed"],
            run_id=self.run_id,
            plan_name=self.plan.name,
            state=state,
            failure_category=failure.category if failure else None,
            failed_step=failure.step_id if failure else None,
            message=failure.message if failure else "all steps completed",
            duration_s=round(duration, 3),
            log_path=self.log.path,
            step_results=step_results,
        )
