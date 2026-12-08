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

import gzip
import json
import threading
import time
from datetime import datetime
from pathlib import Path
from typing import Any, Callable, Literal, Protocol

from pydantic import BaseModel, Field

from ..drivers import Driver, make_drivers, setup_for
from ..faults import check_faults_for_run, parse_fault
from ..orchestrator import Orchestrator, RunResult
from ..plan import Plan, load_plan
from ..report import BadLog, read_run_log
from ..runlog import new_run_id
from .live import SHOWN_EVENTS, RunView, compact, view_from_log

HISTORY_LIMIT = 200
#: s of wall time between two 3D-view frames pushed to the browser (at most 30 a second;
#: a run going faster than real time is shown fast-forward, every frame is still recorded)
PUSH_DT = 1.0 / 30.0
#: s a new run waits for the last one to finish saving its 3D recording (it has ended already)
FINISHING_WAIT_S = 15.0
#: The 3D view's recording of a run, next to its log: runs/<run_id>.motion.json.gz
MOTION_SUFFIX = ".motion.json.gz"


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
    arm_speed: float | None = Field(default=None, gt=0, le=100,
                                    description="pace of the MuJoCo arm as a multiple of real time, e.g. 1 so the "
                                                "dashboard's 3D view shows the moves at their simulated speed; "
                                                "none: as fast as the computer can")
    setup: Literal["auto", "standard", "centrifuge"] = Field(
        default="auto", description="the MuJoCo bench: standard (hotel, OT-2, reader) or centrifuge (plus a "
                                    "centrifuge in the physics, the arm on a rail to reach it); auto: centrifuge "
                                    "when the plan uses the centrifuge. Only the MuJoCo arm has a bench")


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
                            faults=faults, ot2_python=self.ot2_python, arm_speed=opts.arm_speed,
                            setup=opts.setup if opts.setup != "auto" else "standard")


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
        # the dashboard's 3D view (see push_motion)
        self._motion_lock = threading.Lock()
        self._motion_run: str | None = None  # the run the frames belong to
        self._motion_setup = "standard"  # the bench those frames are on
        self._last_frame: dict[str, Any] | None = None
        self._last_wells: list[Any] | None = None
        self._recording: dict[str, Any] | None = None  # the current run's frames, written when it ends
        self._last_push = 0.0
        #: s to wait after a run ends for frames still on their way (ROS 2 topics)
        self.motion_grace_s = 0.5 if backend.mode == "ros" else 0.0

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
        self._wait_for_finishing_run()
        with self._lock:
            if self._orch is not None and self._thread is not None and self._thread.is_alive():
                raise RunBusy(self._orch.run_id)
            path = self.plan_path(opts.plan)
            plan = load_plan(path)
            if opts.step_timeout_s:
                plan = plan.with_timing(timeout_s=opts.step_timeout_s, retry_delay_s=0.0)
            faults = [parse_fault(f) for f in opts.faults]
            check_faults_for_run(plan, faults, ot2=opts.ot2)
            if opts.arm != "mujoco" and opts.setup == "centrifuge":
                raise ValueError("the centrifuge bench needs the MuJoCo arm (the stand-in arm has no bench)")
            setup = setup_for(plan.machines, opts.setup) if opts.arm == "mujoco" else "standard"
            opts = opts.model_copy(update={"setup": setup})  # what the run really used, in its view too
            drivers = self.backend.make_drivers(plan, opts, path.parent.parent)
            run_id = new_run_id()
            view = RunView(run_id, plan, mode=self.mode, options=opts.model_dump())
            run_info = {"simulated": True, "faults": [str(f) for f in faults], "arm": opts.arm, "ot2": opts.ot2,
                        "setup": setup, "started_by": "api"}
            if self.mode == "ros":
                run_info["transport"] = "ros2"
            if opts.step_timeout_s:
                run_info["step_timeout_s"] = opts.step_timeout_s
            orch = Orchestrator(plan, drivers, runs_dir=self.runs_dir, run_id=run_id, run_info=run_info,
                                on_event=lambda rec: self._on_event(view, rec))
            with self._motion_lock:
                self._motion_run, self._last_frame, self._last_wells = run_id, None, None
                self._motion_setup = setup
                self._recording = {"frames": [], "wells": [], "rpm": []}
            arm = drivers.get("arm")
            if callable(getattr(arm, "watch", None)):  # the MuJoCo arm in this process (plain mode)
                arm.watch(self.push_motion)
            self._orch, self._view, self._result = orch, view, None
            self._thread = threading.Thread(target=self._run, args=(orch,), name=f"run-{run_id}", daemon=True)
            self._thread.start()
            return view.to_dict()

    def _wait_for_finishing_run(self) -> None:
        """A run that has ended may still be saving its 3D recording for a moment: wait for
        that (outside the lock, which the run's thread takes on its way out)."""
        with self._lock:
            t, view = self._thread, self._view
        if t is not None and t.is_alive() and view is not None and view.finished:
            t.join(FINISHING_WAIT_S)

    def _run(self, orch: Orchestrator) -> None:
        result = orch.run()
        with self._lock:
            if self._orch is orch:
                self._result = result
        self._finish_motion(orch.run_id)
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
            if orch is None or not alive or (self._view is not None and self._view.finished):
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

    # --- the 3D view ----------------------------------------------------------------------

    def push_motion(self, msg: dict[str, Any]) -> None:
        """One message from the MuJoCo arm (benchpilot/sim/view3d.py): {"kind": "frame", "t", "p"}
        or {"kind": "wells", "rgb"}. Called on the physics thread (plain mode) or by the ROS 2
        subscription (ROS mode). Recorded for the current run, and pushed to the dashboard
        (frames at most PUSH_DT apart in wall time; key frames and well colours always)."""
        kind = msg.get("kind")
        with self._motion_lock:
            run_id = self._motion_run
            if run_id is None:
                return
            rec = self._recording
            if kind == "frame":
                frame = {"t": msg.get("t"), "p": msg.get("p")}
                if "rpm" in msg:
                    frame["rpm"] = msg["rpm"]
                self._last_frame = frame
                if rec is not None:
                    rec["frames"].append([frame["t"], *frame["p"]])
                    if "rpm" in frame:
                        rec["rpm"].append(frame["rpm"])
                now = time.monotonic()
                if not msg.get("key") and now - self._last_push < PUSH_DT:
                    return
                self._last_push = now
                out = {"type": "bench", "run_id": run_id, "setup": self._motion_setup, **frame}
            elif kind == "wells":
                self._last_wells = msg.get("rgb")
                if rec is not None:
                    t = self._last_frame["t"] if self._last_frame else 0.0
                    rec["wells"].append({"t": t, "rgb": self._last_wells})
                out = {"type": "bench_wells", "run_id": run_id, "setup": self._motion_setup, "rgb": self._last_wells}
            else:
                return
        self._broadcast(out)

    def bench_now(self) -> dict[str, Any] | None:
        """The 3D view's latest pose and well colours (for a page that has just opened)."""
        with self._motion_lock:
            if self._motion_run is None or self._last_frame is None:
                return None
            return {"run_id": self._motion_run, "setup": self._motion_setup, "frame": self._last_frame,
                    "wells": self._last_wells}

    def _finish_motion(self, run_id: str) -> None:
        """The run ended: push its last pose and write its recording next to its log."""
        if self.motion_grace_s:
            time.sleep(self.motion_grace_s)
        with self._motion_lock:
            rec, self._recording = self._recording, None
            last = self._last_frame if self._motion_run == run_id else None
            setup = self._motion_setup
        if last is not None:
            self._broadcast({"type": "bench", "run_id": run_id, "setup": setup, **last})
        if not rec or not rec["frames"]:
            return  # the stand-in arm: nothing to draw
        try:
            from ..sim.view3d import FRAME_DT, scene_for_browser

            scene = scene_for_browser(setup=setup)
            data = {"version": 1, "run_id": run_id, "simulated": True, "setup": setup, "frame_dt": FRAME_DT,
                    "bodies": [scene["bodies"][b]["name"] for b in scene["dynamic"]],
                    "wells_order": scene["wells"], "frames": rec["frames"], "wells": rec["wells"]}
            if rec["rpm"] and len(rec["rpm"]) == len(rec["frames"]):
                data["rpm"] = rec["rpm"]
            self.runs_dir.mkdir(parents=True, exist_ok=True)
            path = self.runs_dir / f"{run_id}{MOTION_SUFFIX}"
            with gzip.open(path, "wt", encoding="utf-8") as f:
                json.dump(data, f, separators=(",", ":"))
        except Exception:
            pass  # the recording is a nice-to-have; the run's own log is what counts

    def motion(self, run_id: str) -> dict[str, Any]:
        """A run's recorded 3D motion. Raises LookupError if there is none
        (the stand-in arm, or a run from before the 3D view existed)."""
        if not run_id or any(c in run_id for c in "/\\.") or len(run_id) > 80:
            raise LookupError(f"no run '{run_id}'")
        with self._motion_lock:
            if self._motion_run == run_id and self._recording is not None:  # still going
                from ..sim.view3d import FRAME_DT

                out = {"version": 1, "run_id": run_id, "simulated": True, "setup": self._motion_setup,
                       "frame_dt": FRAME_DT, "partial": True,
                       "frames": list(self._recording["frames"]), "wells": list(self._recording["wells"])}
                if self._recording["rpm"]:
                    out["rpm"] = list(self._recording["rpm"])
                return out
        found = sorted(self.runs_dir.rglob(f"{run_id}{MOTION_SUFFIX}")) if self.runs_dir.is_dir() else []
        if not found:
            raise LookupError(f"run {run_id} has no 3D recording (the stand-in arm, or a run from before the 3D view)")
        with gzip.open(found[0], "rt", encoding="utf-8") as f:
            return json.load(f)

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
