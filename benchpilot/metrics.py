"""Export run logs to PostgreSQL for the Grafana dashboard.

    python -m benchpilot export [FOLDER] --db postgresql://benchpilot:benchpilot@127.0.0.1:5433/benchpilot
    python -m benchpilot export runs --watch 10      # keep the database in step with the folder

Reads every run log (*.jsonl) under FOLDER (default: runs) and writes one row per
run, per step, per retry/timeout/abort and per volume check into the
``benchpilot`` schema. Only logs that are new or changed since the last export
are read again; logs that were deleted are removed from the database.

Every number is a simulation number. The runs used simulated or stand-in
machines, and every failure came from a fault injected on purpose (or a physics
setting such as low plate friction), so the tables describe how BenchPilot
handled the faults it was given, not how reliable a real workcell would be.

The parsing half of this module (``parse_run_log``) needs only the standard
library; writing to PostgreSQL needs ``psycopg`` (see requirements-grafana.txt).
"""

from __future__ import annotations

import argparse
import json
import os
import sys
import time
from dataclasses import dataclass, field
from datetime import datetime
from pathlib import Path
from typing import Any, Iterable

from .report import BadLog, RunSummary, read_run_log

SCHEMA = "benchpilot"
DEFAULT_DB = "postgresql://benchpilot:benchpilot@127.0.0.1:5433/benchpilot"
DB_ENV = "BENCHPILOT_DATABASE_URL"
SINGLE_RUNS = "single runs"  # the group name for logs directly in the runs folder

# Events that mean a machine needed a second try, ran out of time, or was told to stop.
MACHINE_EVENTS = {
    "step_retry": "retry",
    "status_retry": "status_retry",
    "retry_refused": "retry_refused",
    "step_timeout": "timeout",
    "abort_sent": "abort",
    "abort_timeout": "abort_timeout",
    "abort_error": "abort_error",
}

DDL = f"""
CREATE SCHEMA IF NOT EXISTS {SCHEMA};

CREATE TABLE IF NOT EXISTS {SCHEMA}.log_files (
    log_file    text PRIMARY KEY,
    size_bytes  bigint NOT NULL,
    mtime_ns    bigint NOT NULL,
    status      text NOT NULL,          -- complete | incomplete | corrupt | unknown
    reason      text
);

CREATE TABLE IF NOT EXISTS {SCHEMA}.runs (
    log_file          text PRIMARY KEY REFERENCES {SCHEMA}.log_files ON DELETE CASCADE,
    run_id            text NOT NULL,
    batch             text NOT NULL,     -- folder the log is in, e.g. chaos-20261208-101500
    kind              text NOT NULL,     -- chaos | batch | single
    plan              text NOT NULL,
    started_at        timestamptz,
    ended_at          timestamptz,
    outcome           text NOT NULL,     -- DONE or a failure category
    expected_outcome  text,              -- what the safety rules predict for the injected faults
    failed_step       text,
    duration_s        double precision,  -- computer time
    qc_passed         boolean,
    faults_injected   boolean,
    faults            text,
    scenario          text,
    seed              integer,
    arm               text,
    setup             text,
    simulated         boolean NOT NULL DEFAULT true
);

CREATE TABLE IF NOT EXISTS {SCHEMA}.steps (
    log_file     text NOT NULL REFERENCES {SCHEMA}.runs ON DELETE CASCADE,
    step_id      text NOT NULL,
    step_index   integer NOT NULL,       -- 1 = the first step the run started
    machine      text,
    action       text,
    result       text NOT NULL,          -- ok | failed | timeout
    attempts     integer,
    duration_s   double precision,       -- computer time
    sim_seconds  double precision,       -- physics time (MuJoCo arm moves, centrifuge spins)
    PRIMARY KEY (log_file, step_id)
);

CREATE TABLE IF NOT EXISTS {SCHEMA}.machine_events (
    log_file  text NOT NULL REFERENCES {SCHEMA}.runs ON DELETE CASCADE,
    seq       integer NOT NULL,          -- line number in the log
    ts        timestamptz,
    machine   text NOT NULL,
    step_id   text,
    kind      text NOT NULL,             -- retry | status_retry | retry_refused | timeout | abort | abort_timeout | abort_error
    detail    text,
    PRIMARY KEY (log_file, seq)
);

CREATE TABLE IF NOT EXISTS {SCHEMA}.qc (
    log_file                text NOT NULL REFERENCES {SCHEMA}.runs ON DELETE CASCADE,
    step_id                 text NOT NULL,
    passed                  boolean,
    expected_volume_ul      double precision,
    tolerance_pct           double precision,
    wells_checked           integer,
    wells_out_of_tolerance  integer,
    mean_ul                 double precision,
    min_ul                  double precision,
    max_ul                  double precision,
    cv_pct                  double precision,
    PRIMARY KEY (log_file, step_id)
);

CREATE INDEX IF NOT EXISTS runs_started_at ON {SCHEMA}.runs (started_at);
CREATE INDEX IF NOT EXISTS runs_batch ON {SCHEMA}.runs (batch);
"""

TABLES = ("runs", "steps", "machine_events", "qc")


# --- parsing (standard library only) ----------------------------------------


@dataclass
class ParsedLog:
    """Everything the database keeps about one log file."""

    log_file: str
    status: str  # complete | incomplete | corrupt | unknown
    reason: str | None = None
    run: dict[str, Any] | None = None
    steps: list[dict[str, Any]] = field(default_factory=list)
    machine_events: list[dict[str, Any]] = field(default_factory=list)
    qc: list[dict[str, Any]] = field(default_factory=list)


def _ts(value: Any) -> datetime | None:
    if not isinstance(value, str):
        return None
    try:
        t = datetime.fromisoformat(value)
    except ValueError:
        return None
    return t if t.tzinfo else None  # BenchPilot always writes UTC with an offset


def _num(value: Any) -> float | None:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    return float(value)


def _text(value: Any) -> str | None:
    return value if isinstance(value, str) and value else None


def _kind(run_id: str, first: dict[str, Any]) -> str:
    if run_id.startswith("chaos-"):
        return "chaos"
    if "batch" in first:
        return "batch"
    return "single"


def batch_of(path: Path, root: Path) -> str:
    """The group a log belongs to: its folder under the runs folder."""
    rel = path.parent.relative_to(root)
    return SINGLE_RUNS if rel == Path(".") else rel.as_posix()


def parse_run_log(path: str | Path, root: str | Path) -> ParsedLog:
    """Read one log. Never raises for a bad file: a log the report can't use is kept
    as incomplete / corrupt / unknown, with the reason, and has no run rows."""
    path, root = Path(path), Path(root)
    log_file = path.relative_to(root).as_posix()
    summary = read_run_log(path)
    if isinstance(summary, BadLog):
        return ParsedLog(log_file, summary.kind, summary.reason)
    assert isinstance(summary, RunSummary)

    records = [json.loads(line) for line in path.read_bytes().decode("utf-8-sig").splitlines() if line.strip()]
    first, last = records[0], records[-1]

    faults = first.get("faults")
    seed = first.get("seed", first.get("batch_seed"))
    expected = _text(first.get("expected_outcome"))
    run = {
        "log_file": log_file,
        "run_id": summary.run_id,
        "batch": batch_of(path, root),
        "kind": _kind(summary.run_id, first),
        "plan": summary.plan,
        "started_at": _ts(first.get("ts")),
        "ended_at": _ts(last.get("ts")),
        "outcome": summary.outcome,
        "expected_outcome": expected,
        "failed_step": summary.failed_step,
        "duration_s": summary.duration_s,
        "qc_passed": summary.qc_passed,
        "faults_injected": summary.faults_injected,
        "faults": ", ".join(str(f) for f in faults) if isinstance(faults, list) else None,
        "scenario": summary.scenario,
        "seed": seed if isinstance(seed, int) and not isinstance(seed, bool) else None,
        "arm": _text(first.get("arm")),
        "setup": _text(first.get("setup")),
        "simulated": first.get("simulated") is not False,
    }

    steps: dict[str, dict[str, Any]] = {}
    machine_of: dict[str, str] = {}
    events: list[dict[str, Any]] = []
    qc: list[dict[str, Any]] = []
    for seq, r in enumerate(records, start=1):
        ev, sid = r.get("event"), r.get("step_id")
        if ev == "step_started" and isinstance(sid, str):
            machine_of[sid] = _text(r.get("machine")) or "?"
            steps[sid] = {"log_file": log_file, "step_id": sid, "step_index": len(steps) + 1,
                          "machine": machine_of[sid],
                          "action": _text(r.get("action")), "result": "started", "attempts": None,
                          "duration_s": None, "sim_seconds": None}
        elif ev in ("step_ok", "step_failed", "step_timeout") and isinstance(sid, str) and sid in steps:
            s = steps[sid]
            s["result"] = {"step_ok": "ok", "step_failed": "failed", "step_timeout": "timeout"}[ev]
            s["duration_s"] = _num(r.get("duration_s"))
            attempts = r.get("attempts", r.get("attempt"))
            s["attempts"] = attempts if isinstance(attempts, int) and not isinstance(attempts, bool) else None
            data = r.get("data")
            if ev == "step_ok" and isinstance(data, dict):
                s["sim_seconds"] = _num(data.get("sim_seconds"))
        if ev in MACHINE_EVENTS:
            machine = _text(r.get("machine")) or machine_of.get(sid) or "?"
            detail = r.get("error") or r.get("reason") or r.get("detail")
            events.append({"log_file": log_file, "seq": seq, "ts": _ts(r.get("ts")), "machine": machine,
                           "step_id": sid if isinstance(sid, str) else None, "kind": MACHINE_EVENTS[ev],
                           "detail": str(detail) if detail is not None else None})
        if ev == "qc_result" and isinstance(r.get("checks"), dict):
            for check_step, c in r["checks"].items():
                if not isinstance(c, dict):
                    continue
                out = c.get("wells_out_of_tolerance")
                qc.append({
                    "log_file": log_file, "step_id": str(check_step),
                    "passed": c.get("passed") if isinstance(c.get("passed"), bool) else None,
                    "expected_volume_ul": _num(c.get("expected_volume_ul")),
                    "tolerance_pct": _num(c.get("tolerance_pct")),
                    "wells_checked": c.get("wells_checked") if isinstance(c.get("wells_checked"), int) else None,
                    "wells_out_of_tolerance": len(out) if isinstance(out, list) else None,
                    "mean_ul": _num(c.get("mean_ul")), "min_ul": _num(c.get("min_ul")),
                    "max_ul": _num(c.get("max_ul")), "cv_pct": _num(c.get("cv_pct")),
                })
    # A step that started but has no ending line was the one running when the run stopped.
    for s in steps.values():
        if s["result"] == "started":
            s["result"] = "failed" if summary.outcome != "DONE" else "ok"
    return ParsedLog(log_file, "complete", None, run, list(steps.values()), events, qc)


def scan(root: str | Path) -> dict[str, tuple[Path, int, int]]:
    """Every run log under root: relative path -> (path, size, mtime in ns)."""
    root = Path(root)
    found = {}
    for p in sorted(root.rglob("*.jsonl")):
        if p.is_file():
            st = p.stat()
            found[p.relative_to(root).as_posix()] = (p, st.st_size, st.st_mtime_ns)
    return found


# --- writing to PostgreSQL ---------------------------------------------------


def connect(dsn: str):
    try:
        import psycopg
    except ImportError:
        raise SystemExit("The exporter needs psycopg: python -m pip install -r requirements-grafana.txt") from None
    # autocommit: each conn.transaction() block below is then its own real transaction
    return psycopg.connect(dsn, connect_timeout=10, autocommit=True)


def ensure_schema(conn) -> None:
    with conn.transaction():
        conn.execute(DDL)


def _insert(cur, table: str, rows: Iterable[dict[str, Any]]) -> None:
    rows = list(rows)
    if not rows:
        return
    cols = list(rows[0])
    sql = (f"INSERT INTO {SCHEMA}.{table} ({', '.join(cols)}) "
           f"VALUES ({', '.join('%(' + c + ')s' for c in cols)})")
    cur.executemany(sql, rows)


@dataclass
class ExportResult:
    added: int = 0
    updated: int = 0
    removed: int = 0
    unchanged: int = 0
    unusable: int = 0

    def __str__(self) -> str:
        return (f"{self.added} new, {self.updated} changed, {self.removed} removed, "
                f"{self.unchanged} unchanged; {self.unusable} log(s) could not be used")


def export(root: str | Path, conn) -> ExportResult:
    """Bring the database in step with the logs under root. Each log is written in
    its own transaction, so a reader never sees half a run."""
    root = Path(root)
    ensure_schema(conn)
    on_disk = scan(root)
    known = {row[0]: (row[1], row[2]) for row in
             conn.execute(f"SELECT log_file, size_bytes, mtime_ns FROM {SCHEMA}.log_files").fetchall()}
    res = ExportResult()

    for gone in sorted(set(known) - set(on_disk)):
        with conn.transaction():
            conn.execute(f"DELETE FROM {SCHEMA}.log_files WHERE log_file = %s", (gone,))
        res.removed += 1

    for log_file, (path, size, mtime) in on_disk.items():
        if known.get(log_file) == (size, mtime):
            res.unchanged += 1
            continue
        try:
            parsed = parse_run_log(path, root)
        except OSError as exc:  # vanished or locked between scan and read: try again next time
            print(f"skipped {log_file}: {exc}", file=sys.stderr)
            continue
        with conn.transaction(), conn.cursor() as cur:
            cur.execute(f"DELETE FROM {SCHEMA}.log_files WHERE log_file = %s", (log_file,))
            cur.execute(f"INSERT INTO {SCHEMA}.log_files (log_file, size_bytes, mtime_ns, status, reason) "
                        "VALUES (%s, %s, %s, %s, %s)", (log_file, size, mtime, parsed.status, parsed.reason))
            if parsed.run is not None:
                _insert(cur, "runs", [parsed.run])
                _insert(cur, "steps", parsed.steps)
                _insert(cur, "machine_events", parsed.machine_events)
                _insert(cur, "qc", parsed.qc)
        if parsed.run is None:
            res.unusable += 1
        if log_file in known:
            res.updated += 1
        else:
            res.added += 1
    return res


# --- command line ------------------------------------------------------------


def add_arguments(p: argparse.ArgumentParser) -> None:
    p.add_argument("folder", nargs="?", default="runs",
                   help="folder of run logs; subfolders are read too (default: runs)")
    p.add_argument("--db", default=None,
                   help=f"PostgreSQL connection string (default: ${DB_ENV}, else {DEFAULT_DB}, "
                        "the database started by grafana/docker-compose.yml)")
    p.add_argument("--watch", type=float, default=None, metavar="SECONDS",
                   help="keep running, and export again every SECONDS")


def run_export(args: argparse.Namespace) -> int:
    folder = Path(args.folder)
    dsn = args.db or os.environ.get(DB_ENV) or DEFAULT_DB
    if args.watch is not None and args.watch <= 0:
        print("error: --watch needs a number of seconds above 0", file=sys.stderr)
        return 2
    if not folder.is_dir():
        if args.watch is None:
            print(f"error: '{folder}' is not a folder", file=sys.stderr)
            return 2
        folder.mkdir(parents=True, exist_ok=True)

    conn = _connect_with_retry(dsn, wait=args.watch is not None)
    try:
        while True:
            try:
                res = export(folder, conn)
            except Exception as exc:  # a lost connection in watch mode: reconnect and carry on
                if args.watch is None:
                    raise
                print(f"export failed ({type(exc).__name__}: {exc}); trying again", file=sys.stderr)
                conn.close()
                time.sleep(args.watch)
                conn = _connect_with_retry(dsn, wait=True)
                continue
            if args.watch is None or res.added or res.updated or res.removed:
                print(f"{datetime.now():%H:%M:%S}  {folder}: {res}", flush=True)
            if args.watch is None:
                return 0
            time.sleep(args.watch)
    except KeyboardInterrupt:
        return 0
    finally:
        conn.close()


def _connect_with_retry(dsn: str, wait: bool):
    """In watch mode the database may still be starting: keep trying for a minute."""
    deadline = time.monotonic() + (60 if wait else 0)
    while True:
        try:
            return connect(dsn)
        except SystemExit:
            raise
        except Exception as exc:
            if time.monotonic() >= deadline:
                raise SystemExit(f"Could not reach the database ({type(exc).__name__}: {exc}). "
                                 "Is it running? docker compose -f grafana/docker-compose.yml up -d") from None
            time.sleep(2)


def main(argv: list[str] | None = None) -> int:
    p = argparse.ArgumentParser(prog="python -m benchpilot.metrics",
                                description="Export simulated BenchPilot run logs to PostgreSQL for Grafana")
    add_arguments(p)
    return run_export(p.parse_args(argv))


if __name__ == "__main__":
    sys.exit(main())
