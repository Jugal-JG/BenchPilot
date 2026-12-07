"""RunManager: starts, watches and aborts runs for the REST API, one at a time.

It does not care how the machines are reached. A *backend* builds the drivers
for each run:

  PlainBackend   the machines are Python objects in this process
                 (`python -m benchpilot serve`, Windows or Ubuntu)
  RosBackend     the machines are the workcell node's ROS 2 actions and services
                 (benchpilot_ros.api_node, started by `ros2 launch benchpilot_ros api.launch.py`)

Either way the run itself is the same Orchestrator (same state machine, retries,
safe stop and .jsonl log), so the API's answers are the same in both modes.

Every number it reports is a simulation number.
"""

from __future__ import annotations

import threading
from datetime import datetime
from pathlib import Path
from typing import Any, Callable, Literal, Protocol

from pydantic import BaseModel, Field

from ..drivers import Driver, make_drivers
from ..faults import check_faults_for_run, parse_fault
from ..orchestrator import Orchestrator, RunResult
from ..plan import Plan, load_plan
from ..report import BadLog, read_run_log
from ..runlog import new_run_id
from .live import SHOWN_EVENTS, RunView, compact, view_from_log

HISTORY_LIMIT = 200


class RunOptions(BaseModel):
    """What POST /api/runs takes. Only `plan` is required."""

    plan: str = Field(description="the plan's file name in plans/, without .yaml, e.g. water_run")
    faults: list[str] = Field(default_factory=list,
                              description="faults to inject on purpose, e.g. ['arm_ot2_to_reader:drop_plate']")
    arm: Literal["mujoco", "fake"] = "mujoco"
    ot2: Literal["sim", "fake"] = "sim"
    step_timeout_s: float | None = Field(default=None, gt=0, le=600,
                                         description="replace every step's timeout (and make retry delays 0), "
                                                     "e.g. 3 so a hang fault takes seconds")
    speed: float = Field(default=1.0, gt=0, le=1000, description="speed of the fake machines (not the MuJoCo arm)")


class RunBusy(RuntimeError):
    """A run is already going; only one at a time."""

    def __init__(self, run_id: str) -> None:
        super().__init__(f"run {run_id} is still going; abort it or wait for it to end (one run at a time)")
        self.run_id = run_id


class Backend(Protocol):
    mode: str

    def make_drivers(self, plan: Plan, opts: RunOptions, base_dir: Path) -> dict[str, Driver]: ...


class PlainBackend:
    """The machines run in this process, exactly as `python -m benchpilot run` builds them."""

    mode = "plain"

    def __init__(self, ot2_python: str | None = None) -> None:
        self.ot2_python = ot2_python

    def make_drivers(self, plan: Plan, opts: RunOptions, base_dir: Path) -> dict[str, Driver]:
        faults = [parse_fault(f) for f in opts.faults]
        return make_drivers(ot2=opts.ot2, arm=opts.arm, base_dir=base_dir, time_scale=1.0 / opts.speed,
                            faults=faults, ot2_python=self.ot2_python)


class RunManager:
    def __init__(self, backend: Backend, *, root: str | Path, runs_dir: str | Path | None = None,
                 plans_dir: str | Path | None = None,
                 on_record: Callable[[dict[str, Any]], None] | None = None) -> None:
        self.backend = backend
        #: Also called with every log line of every run (ROS mode publishes them as topics).
        self.on_record = on_record
        self.root = Path(root).resolve()
        self.plans_dir = Path(plans_dir).resolve() if plans_dir else self.root / "plans"
        self.runs_dir = Path(runs_dir).resolve() if runs_dir else self.root / "runs"
        self._lock = threading.Lock()
        self._orch: Orchestrator | None = None
        self._thread: threading.Thread | None = None
        self._view: RunView | None = None  # the current run, or the last one this server started
        self._result: RunResult | None = None
        self._listeners: list[Callable[[dict[str, Any]], None]] = []

    @property
    def mode(self) -> str:
        return self.backend.mode

    # --- plans ---------------------------------------------------------------------

    def list_plans(self) -> list[dict[str, Any]]:
        out = []
        for path in sorted(self.plans_dir.glob("*.yaml")):
            entry: dict[str, Any] = {"id": path.stem, "file": f"plans/{path.name}"}
            try:
                plan = load_plan(path)
            except Exception as exc:  # a broken plan is listed with its error, never hidden
                entry.update(valid=False, error=str(exc).splitlines()[0])
            else:
                entry.update(valid=True, name=plan.name, description=plan.description,
                             machines=sorted(plan.machines), n_steps=len(plan.steps),
                             steps=[{"id": s.id, "machine": s.machine, "action": s.action,
                                     "description": s.description, "timeout_s": s.timeout_s}
                                    for s in plan.steps])
            out.append(entry)
        return out

    def plan_path(self, plan_id: str) -> Path:
        if not plan_id or "/" in plan_id or "\\" in plan_id or plan_id.startswith("."):
            raise ValueError(f"bad plan name '{plan_id}'")
        path = self.plans_dir / f"{plan_id}.yaml"
        if not path.is_file():
            known = ", ".join(p.stem for p in sorted(self.plans_dir.glob("*.yaml")))
            raise LookupError(f"no plan '{plan_id}' in plans/ (have: {known})")
        return path

    # --- runs ----------------------------------------------------------------------

    def start(self, opts: RunOptions) -> dict[str, Any]:
        """Start a run in the background and return its first view. Raises RunBusy if
        one is going, LookupError for an unknown plan, ValueError for bad options."""
        with self._lock:
            if self._orch is not None and self._thread is not None and self._thread.is_alive():
                raise RunBusy(self._orch.run_id)
            path = self.plan_path(opts.plan)
            plan = load_plan(path)
            if opts.step_timeout_s:
                plan = plan.with_timing(timeout_s=opts.step_timeout_s, retry_delay_s=0.0)
            faults = [parse_fault(f) for f in opts.faults]
            check_faults_for_run(plan, faults, ot2=opts.ot2)
            drivers = self.backend.make_drivers(plan, opts, path.parent.parent)
            run_id = new_run_id()
            view = RunView(run_id, plan, mode=self.mode, options=opts.model_dump())
            run_info = {"simulated": True, "faults": [str(f) for f in faults], "arm": opts.arm, "ot2": opts.ot2,
                        "started_by": "api"}
            if self.mode == "ros":
                run_info["transport"] = "ros2"
            if opts.step_timeout_s:
                run_info["step_timeout_s"] = opts.step_timeout_s
            orch = Orchestrator(plan, drivers, runs_dir=self.runs_dir, run_id=run_id, run_info=run_info,
                                on_event=lambda rec: self._on_event(view, rec))
            self._orch, self._view, self._result = orch, view, None
            self._thread = threading.Thread(target=self._run, args=(orch,), name=f"run-{run_id}", daemon=True)
            self._thread.start()
            return view.to_dict()

    def _run(self, orch: Orchestrator) -> None:
        result = orch.run()
        with self._lock:
            if self._orch is orch:
                self._result = result
        self._broadcast({"type": "run_finished", "run": self._view.to_dict(events=False) if self._view else None})

    def _on_event(self, view: RunView, record: dict[str, Any]) -> None:
        if self.on_record is not None:
            try:
                self.on_record(record)
            except Exception:
                pass
        view.apply(record)
        shown = record.get("event") in SHOWN_EVENTS
        self._broadcast({"type": "event",
                         "event": {k: compact(v) for k, v in record.items()} if shown else None,
                         "run": view.to_dict(events=False)})

    def abort(self, run_id: str | None = None) -> dict[str, Any]:
        """Ask the current run to stop. Raises LookupError if no run is going (or a
        different run id was given). The run then safe-stops: OPERATOR_ABORT."""
        with self._lock:
            orch = self._orch
            alive = self._thread is not None and self._thread.is_alive()
            if orch is None or not alive:
                raise LookupError("no run is going")
            if run_id and run_id != orch.run_id:
                raise LookupError(f"run {run_id} is not the current run ({orch.run_id})")
            accepted = orch.request_abort("aborted by operator (REST API)")
        return {"run_id": orch.run_id, "abort_requested": True, "accepted": accepted,
                "note": "the run safe-stops: every machine is told to abort; the run ends FAILED, OPERATOR_ABORT"}

    def wait(self, timeout_s: float | None = None) -> bool:
        """Wait for the current run to end (tests). True if it ended."""
        t = self._thread
        if t is None:
            return True
        t.join(timeout_s)
        return not t.is_alive()

    @property
    def busy(self) -> bool:
        return self._thread is not None and self._thread.is_alive()

    def current(self) -> dict[str, Any] | None:
        """The run that is going, or the last one this server started (None before any)."""
        return self._view.to_dict() if self._view else None

    def get(self, run_id: str) -> dict[str, Any]:
        if self._view is not None and self._view.run_id == run_id:
            return self._view.to_dict()
        path = self._find_log(run_id)
        plan = None
        summary = read_run_log(path)
        if not isinstance(summary, BadLog):
            try:
                plan = load_plan(self.plan_path(summary.plan))
            except Exception:
                plan = None
        view = view_from_log(path, plan)
        out = view.to_dict()
        out["log"] = str(path.relative_to(self.root)) if path.is_relative_to(self.root) else str(path)
        return out

    def _find_log(self, run_id: str) -> Path:
        if not run_id or any(c in run_id for c in "/\\.") or len(run_id) > 80:
            raise LookupError(f"no run '{run_id}'")
        found = sorted(self.runs_dir.rglob(f"{run_id}.jsonl")) if self.runs_dir.is_dir() else []
        if not found:
            raise LookupError(f"no run '{run_id}' in {self.runs_dir}")
        return found[0]

    def history(self, limit: int = 50) -> list[dict[str, Any]]:
        """Past runs from the log files, newest first. Every log is listed, also the
        ones that didn't finish (outcome INCOMPLETE) or can't be read (CORRUPT)."""
        if not self.runs_dir.is_dir():
            return []
        paths = sorted(self.runs_dir.rglob("*.jsonl"), key=lambda p: p.stat().st_mtime, reverse=True)
        out = []
        for path in paths[: min(limit, HISTORY_LIMIT)]:
            s = read_run_log(path)
            rel = str(path.relative_to(self.runs_dir))
            folder = str(path.parent.relative_to(self.runs_dir)) if path.parent != self.runs_dir else ""
            mtime = datetime.fromtimestamp(path.stat().st_mtime).astimezone().isoformat(timespec="seconds")
            if isinstance(s, BadLog):
                going = self.busy and self._orch is not None and path.stem == self._orch.run_id
                out.append({"run_id": path.stem, "log": rel, "folder": folder, "time": mtime,
                            "outcome": "RUNNING" if going else s.kind.upper(), "reason": s.reason})
                continue
            out.append({"run_id": s.run_id, "log": rel, "folder": folder, "time": mtime, "plan": s.plan,
                        "outcome": s.outcome, "failed_step": s.failed_step, "duration_s": s.duration_s,
                        "qc_passed": s.qc_passed, "scenario": s.scenario})
        return out

    # --- live updates ------------------------------------------------------------------

    def subscribe(self, fn: Callable[[dict[str, Any]], None]) -> Callable[[], None]:
        self._listeners.append(fn)
        return lambda: self._listeners.remove(fn) if fn in self._listeners else None

    def _broadcast(self, message: dict[str, Any]) -> None:
        for fn in list(self._listeners):
            try:
                fn(message)
            except Exception:
                pass  # a closed browser tab must never break a run
