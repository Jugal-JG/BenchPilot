"""Structured run log: one JSON object per line in runs/<run_id>.jsonl."""

from __future__ import annotations

import json
import uuid
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Callable


def _compact(v: Any, limit: int = 12) -> Any:
    """For the console only: shorten big per-well tables to '<96 values>'.
    The .jsonl file always keeps the full data."""
    if isinstance(v, dict):
        return f"<{len(v)} values>" if len(v) > limit else {k: _compact(x, limit) for k, x in v.items()}
    if isinstance(v, list) and len(v) > limit:
        return f"<{len(v)} items>"
    return v


def new_run_id() -> str:
    """E.g. 20261205-142301-3f9a1c: sortable by time, unique enough."""
    return datetime.now().strftime("%Y%m%d-%H%M%S") + "-" + uuid.uuid4().hex[:6]


class RunLogger:
    def __init__(self, runs_dir: str | Path, run_id: str, echo: bool = False,
                 listeners: list[Callable[[dict[str, Any]], None]] | None = None) -> None:
        self.run_id = run_id
        self.echo = echo
        #: Called with every record right after it is written (e.g. the ROS 2
        #: scheduler publishes each one on /benchpilot/run_events). A listener
        #: that raises is ignored: the log file must never depend on it.
        self.listeners = list(listeners or [])
        runs_dir = Path(runs_dir)
        runs_dir.mkdir(parents=True, exist_ok=True)
        self.path = runs_dir / f"{run_id}.jsonl"
        self._file = open(self.path, "a", encoding="utf-8")

    def event(
        self,
        event: str,
        *,
        state: str,
        step_id: str | None = None,
        duration_s: float | None = None,
        **extra: Any,
    ) -> dict[str, Any]:
        record = {
            "ts": datetime.now(timezone.utc).isoformat(timespec="milliseconds"),
            "run_id": self.run_id,
            "step_id": step_id,
            "event": event,
            "duration_s": None if duration_s is None else round(duration_s, 3),
            "state": state,
            **extra,
        }
        self._file.write(json.dumps(record, default=str) + "\n")
        self._file.flush()  # so the file is complete even if the process dies
        if self.echo:
            self._print(record)
        for listener in self.listeners:
            try:
                listener(record)
            except Exception:
                pass
        return record

    def close(self) -> None:
        self._file.close()

    @staticmethod
    def _print(r: dict[str, Any]) -> None:
        step = f" [{r['step_id']}]" if r["step_id"] else ""
        dur = f" {r['duration_s']:.2f}s" if r["duration_s"] is not None else ""
        extra = {k: _compact(v) for k, v in r.items()
                 if k not in {"ts", "run_id", "step_id", "event", "duration_s", "state"}}
        tail = f"  {extra}" if extra else ""
        local = datetime.fromisoformat(r["ts"]).astimezone().strftime("%H:%M:%S.%f")[:-3]
        print(f"{local}  {r['state']:<10} {r['event']}{step}{dur}{tail}")
