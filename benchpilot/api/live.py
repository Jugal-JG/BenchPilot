"""The live picture of one run, built only from its log lines.

Every run writes the same log lines (runs/<run_id>.jsonl), in plain Python and
over ROS 2 alike. RunView reads them one by one and keeps what a person
watching the run wants to see: the run's state, the step it is on, each step's
outcome, each machine's last known status and, the moment the run stops, the
failure category. The API pushes a RunView after every log line, and builds
the same view for an old run by reading its log file.

Machine status comes from the log, not from asking the machines: asking
(driver.status()) would use up an injected status_glitch fault and change the
run being watched. So a machine's status here is "what the run last saw":

    NOT_CONNECTED   before preflight reached it
    IDLE            connected and ready, or its last step finished OK
    BUSY            running a step
    ERROR           its last step failed or timed out
    ABORTED / ...   what it reported after the safe stop's abort

Every number in it is a simulation number.
"""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any

from ..plan import Plan

#: Log lines a viewer is shown in the run's event list. Lines like "state_changed"
#: are still applied to the view; they are just not worth a row each.
SHOWN_EVENTS = {
    "run_started", "step_started", "step_ok", "step_failed", "step_timeout", "step_retry", "retry_refused",
    "status_retry", "abort_requested", "abort_sent", "abort_timeout", "abort_error", "qc_result",
    "run_done", "run_failed", "state_changed",
}
#: How many recent events a live view keeps (the log file keeps all of them).
EVENT_LIMIT = 200
FINAL_STATES = {"DONE", "FAILED"}


def compact(value: Any, limit: int = 12) -> Any:
    """Shrink big tables (96 absorbance values) so a pushed update stays small."""
    if isinstance(value, dict):
        if len(value) > limit:
            return f"<{len(value)} values>"
        return {k: compact(v, limit) for k, v in value.items()}
    if isinstance(value, list) and len(value) > limit:
        return f"<{len(value)} items>"
    return value


class RunView:
    def __init__(self, run_id: str, plan: Plan | None = None, *, mode: str = "plain",
                 options: dict[str, Any] | None = None) -> None:
        self.run_id = run_id
        self.mode = mode
        self.options = dict(options or {})
        self.plan_name = plan.name if plan else None
        self.state = "IDLE"
        self.current_step: str | None = None
        self.steps: list[dict[str, Any]] = []
        self._machine_of: dict[str, str] = {}
        self.machines: dict[str, dict[str, Any]] = {}
        if plan is not None:
            self._set_plan(plan)
        self.failure_category: str | None = None
        self.failed_step: str | None = None
        self.message = ""
        self.qc: dict[str, Any] | None = None
        self.faults: list[str] = []
        self.started_at: str | None = None
        self.ended_at: str | None = None
        self.duration_s: float | None = None
        self.abort_requested = False
        self.events: list[dict[str, Any]] = []
        self.n_events = 0

    def _set_plan(self, plan: Plan) -> None:
        self.plan_name = plan.name
        self.steps = [{"id": s.id, "machine": s.machine, "action": s.action, "description": s.description,
                       "status": "pending", "attempts": 0, "duration_s": None, "error": None, "sim_seconds": None}
                      for s in plan.steps]
        self._machine_of = {s.id: s.machine for s in plan.steps}
        self.machines = {m: {"state": "NOT_CONNECTED", "detail": "", "holding_plate": None}
                         for m in sorted(plan.machines)}

    # --- one log line ------------------------------------------------------------

    def apply(self, r: dict[str, Any]) -> None:
        ev = r.get("event")
        self.n_events += 1
        if isinstance(r.get("state"), str):
            self.state = r["state"]
        sid = r.get("step_id")
        step = self._step(sid)

        if ev == "run_started":
            self.started_at = r.get("ts")
            self.faults = list(r.get("faults") or [])
            if self.plan_name is None:
                self.plan_name = r.get("plan")
        elif ev == "state_changed":
            self.state = r.get("to_state", self.state)
        elif ev == "step_started":
            self.current_step = sid
            if step is not None:
                step["status"] = "running"
                step["attempts"] = max(step["attempts"], 1)
            self._machine(sid, "BUSY", f"{r.get('action', '')}")
        elif ev == "machine_ready":
            self._set_machine(r.get("machine"), "IDLE", r.get("detail") or "")
        elif ev == "status_retry":
            self._set_machine(r.get("machine"), r.get("seen") or "BUSY", r.get("detail") or "")
        elif ev == "step_retry":
            if step is not None:
                step["status"] = "retrying"
                step["attempts"] = int(r.get("attempt") or 0) + 1
                step["error"] = r.get("error")
        elif ev == "step_ok":
            if step is not None:
                step["status"] = "ok"
                step["duration_s"] = r.get("duration_s")
                step["error"] = None
                if r.get("attempts"):
                    step["attempts"] = r["attempts"]
                data = r.get("data") or {}
                if isinstance(data, dict) and isinstance(data.get("sim_seconds"), (int, float)):
                    step["sim_seconds"] = data["sim_seconds"]
            self._machine(sid, "IDLE", "")
        elif ev in ("step_failed", "step_timeout"):
            if step is not None:
                step["status"] = "timeout" if ev == "step_timeout" else "failed"
                step["duration_s"] = r.get("duration_s")
                step["error"] = r.get("error") or (f"no answer within {r.get('timeout_s')} s"
                                                   if ev == "step_timeout" else None)
            self._machine(sid, "ERROR", r.get("error_code") or ("TIMEOUT" if ev == "step_timeout" else ""))
        elif ev == "abort_requested":
            self.abort_requested = True
            if step is not None and step["status"] in ("running", "retrying"):
                step["status"] = "aborted"
                step["error"] = r.get("reason")
        elif ev == "abort_sent":
            self._set_machine(r.get("machine"), "ABORTED", "abort sent")
        elif ev == "abort_timeout":
            self._set_machine(r.get("machine"), "UNKNOWN", "did not answer the abort")
        elif ev == "abort_error":
            self._set_machine(r.get("machine"), "UNKNOWN", r.get("error") or "abort failed")
        elif ev == "status_after_abort":
            m = r.get("machine")
            self._set_machine(m, r.get("machine_state") or "UNKNOWN", r.get("detail") or r.get("error") or "")
            if m in self.machines:
                self.machines[m]["holding_plate"] = r.get("holding_plate")
        elif ev == "qc_result":
            self.qc = {"passed": r.get("passed"), "checks": compact(r.get("checks"), 30)}
        elif ev == "run_done":
            self.state, self.current_step = "DONE", None
            self.ended_at, self.duration_s = r.get("ts"), r.get("duration_s")
            self.message = "all steps completed"
        elif ev == "run_failed":
            self.state = "FAILED"
            self.ended_at, self.duration_s = r.get("ts"), r.get("duration_s")
            self.failure_category = r.get("failure_category")
            self.failed_step = sid
            self.message = r.get("error") or ""
            self.current_step = None
            for s in self.steps:  # steps that never started stay "pending"; say so plainly
                if s["status"] == "pending":
                    s["status"] = "skipped"

        if ev in SHOWN_EVENTS:
            row = {k: compact(v) for k, v in r.items() if k not in ("run_id",)}
            self.events.append(row)
            if len(self.events) > EVENT_LIMIT:
                del self.events[: len(self.events) - EVENT_LIMIT]

    def _step(self, sid: Any) -> dict[str, Any] | None:
        if not isinstance(sid, str):
            return None
        for s in self.steps:
            if s["id"] == sid:
                return s
        return None

    def _machine(self, sid: Any, state: str, detail: str) -> None:
        self._set_machine(self._machine_of.get(sid) if isinstance(sid, str) else None, state, detail)

    def _set_machine(self, machine: Any, state: str, detail: str) -> None:
        if not isinstance(machine, str) or machine == "orchestrator":
            return
        entry = self.machines.setdefault(machine, {"state": "NOT_CONNECTED", "detail": "", "holding_plate": None})
        entry["state"], entry["detail"] = state, detail

    # --- out ---------------------------------------------------------------------

    @property
    def finished(self) -> bool:
        return self.state in FINAL_STATES and self.ended_at is not None

    def to_dict(self, *, events: bool = True) -> dict[str, Any]:
        out = {
            "run_id": self.run_id, "plan": self.plan_name, "mode": self.mode, "options": self.options,
            "state": self.state, "finished": self.finished, "current_step": self.current_step,
            "steps": self.steps, "machines": self.machines,
            "failure_category": self.failure_category, "failed_step": self.failed_step, "message": self.message,
            "qc": self.qc, "faults": self.faults, "started_at": self.started_at, "ended_at": self.ended_at,
            "duration_s": self.duration_s, "abort_requested": self.abort_requested, "n_events": self.n_events,
            "simulated": True,
        }
        if events:
            out["events"] = self.events
        return out


def view_from_log(path: str | Path, plan: Plan | None = None) -> RunView:
    """Rebuild a run's view from its .jsonl log (an old run, or one another program ran)."""
    path = Path(path)
    view = RunView(path.stem, plan, mode="log")
    for line in path.read_text(encoding="utf-8-sig").splitlines():
        if not line.strip():
            continue
        try:
            rec = json.loads(line)
        except ValueError:
            break  # a cut-off last line: the run did not finish writing
        if isinstance(rec, dict):
            if rec.get("event") == "run_started":
                view.mode = "ros" if rec.get("transport") == "ros2" else "plain"
                view.options = {k: rec[k] for k in ("arm", "ot2", "faults", "step_timeout_s", "setup") if k in rec}
            view.apply(rec)
    return view
