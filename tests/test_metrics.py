"""The Grafana exporter: run logs -> rows, and (with a test database) -> PostgreSQL.

The parsing tests run everywhere. The database tests need psycopg and a
throwaway PostgreSQL database named in BENCHPILOT_TEST_DATABASE_URL (CI starts
one); they drop and recreate the ``benchpilot`` schema, so never point that
variable at a database you care about. They also run every query of the
provisioned Grafana dashboard against the exported data.
"""

import json
import os
import re
from collections import Counter
from pathlib import Path

import pytest

from benchpilot.batch import DEFAULT_MENU, run_batch
from benchpilot.chaos import run_chaos
from benchpilot.metrics import MACHINE_EVENTS, SINGLE_RUNS, TABLES, batch_of, parse_run_log, scan
from benchpilot.report import build_report

ROOT = Path(__file__).resolve().parents[1]
GRAFANA = ROOT / "grafana"
DASHBOARD = GRAFANA / "dashboards" / "benchpilot-simulated-runs.json"


@pytest.fixture(scope="module")
def runs_root(tmp_path_factory):
    """A runs folder like a real one: a 15-run batch (every menu scenario once), a
    30-run chaos test, one single run in the top folder, and one unfinished log."""
    from benchpilot.plan import load_plan

    plan = load_plan(ROOT / "plans" / "water_run.yaml")
    root = tmp_path_factory.mktemp("runs")
    run_batch(plan, runs=len(DEFAULT_MENU), seed=1, arm="fake", runs_dir=root / "batch-a")
    run_chaos(plan, runs=30, seed=0, runs_dir=root / "chaos-a")
    run_batch(plan, runs=1, seed=0, arm="fake", runs_dir=root)  # lands directly in runs/
    first = sorted((root / "batch-a").glob("*.jsonl"))[0]
    cut = first.read_text(encoding="utf-8").splitlines()[:5]
    (root / "chaos-a" / "unfinished.jsonl").write_text("\n".join(cut) + "\n", encoding="utf-8")
    return root


def parsed(root):
    return {k: parse_run_log(p, root) for k, (p, _, _) in scan(root).items()}


# --- parsing -----------------------------------------------------------------


def test_every_log_is_found_and_grouped_by_folder(runs_root):
    logs = parsed(runs_root)
    groups = Counter(p.run["batch"] for p in logs.values() if p.run)
    assert groups == {"batch-a": 15, "chaos-a": 30, SINGLE_RUNS: 1}
    assert batch_of(runs_root / "batch-a" / "x.jsonl", runs_root) == "batch-a"
    kinds = Counter(p.run["kind"] for p in logs.values() if p.run)
    assert kinds == {"batch": 16, "chaos": 30}


def test_outcomes_match_the_run_report(runs_root):
    """The exporter and `benchpilot report` read the same logs the same way."""
    rep = build_report(runs_root)
    logs = parsed(runs_root)
    assert Counter(p.run["outcome"] for p in logs.values() if p.run) == rep.outcomes
    unusable = {p.log_file: p.status for p in logs.values() if p.run is None}
    assert unusable == {"chaos-a/unfinished.jsonl": "incomplete"}


def test_chaos_and_batch_logs_record_the_predicted_outcome(runs_root):
    runs = [p.run for p in parsed(runs_root).values() if p.run]
    assert all(r["expected_outcome"] for r in runs)
    assert all(r["outcome"] == r["expected_outcome"] for r in runs)
    assert all(r["simulated"] for r in runs)


def test_retries_and_timeouts_are_counted_per_machine(runs_root):
    logs = parsed(runs_root)
    by_scenario = {p.run["scenario"]: p for p in logs.values() if p.run and p.run["batch"] == "batch-a"}

    once = by_scenario["reader read fails once, then retried"]
    assert [(e["machine"], e["kind"]) for e in once.machine_events] == [("reader", "retry")]
    read = next(s for s in once.steps if s["step_id"] == "reader_read")
    assert (read["result"], read["attempts"]) == ("ok", 2)
    assert once.run["outcome"] == "DONE"

    three = by_scenario["reader read fails 3 times"]
    kinds = [(e["machine"], e["kind"]) for e in three.machine_events]
    assert kinds.count(("reader", "retry")) == 2  # 3 tries in all: 2 retries, then refused
    assert ("reader", "retry_refused") in kinds

    glitch = by_scenario["reader busy once at preflight"]
    assert ("reader", "status_retry") in [(e["machine"], e["kind"]) for e in glitch.machine_events]

    hang = by_scenario["arm hangs (3rd move)"]
    assert ("arm", "timeout") in [(e["machine"], e["kind"]) for e in hang.machine_events]
    assert any(e["kind"] == "abort" for e in hang.machine_events)
    move = next(s for s in hang.steps if s["step_id"] == "arm_reader_to_hotel")
    assert move["result"] == "timeout"
    assert set(e["kind"] for p in logs.values() for e in p.machine_events) <= set(MACHINE_EVENTS.values())


def test_steps_keep_their_order_and_machine(runs_root):
    clean = next(p for p in parsed(runs_root).values() if p.run and p.run["scenario"] == "no fault")
    assert [s["step_id"] for s in sorted(clean.steps, key=lambda s: s["step_index"])] == [
        "preflight", "arm_hotel_to_ot2", "ot2_run_protocol", "reader_open_tray",
        "arm_ot2_to_reader", "reader_read", "arm_reader_to_hotel"]
    assert {s["step_id"]: s["machine"] for s in clean.steps}["reader_read"] == "reader"
    assert all(s["result"] == "ok" and s["duration_s"] is not None for s in clean.steps)


def test_volume_check_rows(runs_root):
    logs = parsed(runs_root)
    clean = next(p for p in logs.values() if p.run and p.run["scenario"] == "no fault")
    (qc,) = clean.qc
    assert qc["step_id"] == "reader_read" and qc["passed"] is True
    assert qc["wells_checked"] == 96 and qc["wells_out_of_tolerance"] == 0
    assert 95 <= qc["mean_ul"] <= 105 and qc["expected_volume_ul"] == 100
    dropped = next(p for p in logs.values() if p.run and p.run["scenario"] == "arm drops plate (2nd move)")
    assert dropped.qc == [] and dropped.run["outcome"] == "PLATE_DROPPED"


def test_bad_lines_never_raise(tmp_path):
    (tmp_path / "junk.jsonl").write_bytes(b"\xff\xfe not text")
    (tmp_path / "other.jsonl").write_text('{"hello": 1}\n', encoding="utf-8")
    (tmp_path / "empty.jsonl").write_text("", encoding="utf-8")
    got = {k: (p.status, p.run) for k, p in parsed(tmp_path).items()}
    assert got == {"junk.jsonl": ("corrupt", None), "other.jsonl": ("unknown", None),
                   "empty.jsonl": ("corrupt", None)}


# --- the Grafana files ---------------------------------------------------------


def dashboard():
    return json.loads(DASHBOARD.read_text(encoding="utf-8"))


def queries():
    d = dashboard()
    out = [(p["title"], t["rawSql"]) for p in d["panels"] for t in p.get("targets", [])]
    out += [("variable " + v["name"], v["query"]) for v in d["templating"]["list"]]
    return out


def test_dashboard_uses_the_provisioned_datasource():
    ds = (GRAFANA / "provisioning" / "datasources" / "benchpilot.yml").read_text(encoding="utf-8")
    uid = re.search(r"uid:\s*(\S+)", ds).group(1)
    d = dashboard()
    for p in d["panels"]:
        if p["type"] != "text":
            assert p["datasource"]["uid"] == uid, p["title"]
            assert all(t["datasource"]["uid"] == uid for t in p["targets"]), p["title"]
    assert len({p["id"] for p in d["panels"]}) == len(d["panels"])


def test_dashboard_says_it_is_simulated():
    d = dashboard()
    banner = next(p for p in d["panels"] if p["type"] == "text")["options"]["content"]
    assert "Simulated runs only" in banner and "not** a measure" in banner
    assert "simulated" in d["title"].lower()


def test_dashboard_queries_only_read_exported_tables():
    known = set(TABLES) | {"log_files"}
    for title, sql in queries():
        assert re.match(r"\s*SELECT\b", sql, re.I), title
        assert not re.search(r"\b(INSERT|UPDATE|DELETE|DROP|ALTER|CREATE)\b", sql, re.I), title
        for table in re.findall(r"benchpilot\.(\w+)", sql):
            assert table in known, (title, table)


# --- PostgreSQL (needs a throwaway database) ------------------------------------

DSN = os.environ.get("BENCHPILOT_TEST_DATABASE_URL")
psycopg = pytest.importorskip("psycopg") if DSN else None
needs_db = pytest.mark.skipif(not DSN, reason="set BENCHPILOT_TEST_DATABASE_URL to a throwaway PostgreSQL database")


@pytest.fixture
def db():
    from benchpilot.metrics import connect

    conn = connect(DSN)
    conn.execute("DROP SCHEMA IF EXISTS benchpilot CASCADE")
    yield conn
    conn.close()


def count(conn, table, where="true"):
    return conn.execute(f"SELECT count(*) FROM benchpilot.{table} WHERE {where}").fetchone()[0]


@needs_db
def test_export_writes_every_run_and_only_changed_logs_again(db, runs_root, tmp_path):
    import shutil

    from benchpilot.metrics import export

    root = tmp_path / "runs"
    shutil.copytree(runs_root, root)
    res = export(root, db)
    assert (res.added, res.unusable) == (47, 1)
    assert count(db, "runs") == 46 and count(db, "log_files") == 47
    assert count(db, "log_files", "status = 'incomplete'") == 1
    assert count(db, "qc") == count(db, "runs", "outcome = 'DONE'")
    assert count(db, "machine_events", "kind = 'retry' AND machine = 'reader'") >= 3

    again = export(root, db)
    assert (again.added, again.updated, again.removed, again.unchanged) == (0, 0, 0, 47)

    # the unfinished run finishes: copy a complete log over it
    done = next((root / "batch-a").glob("*.jsonl"))
    unfinished = root / "chaos-a" / "unfinished.jsonl"
    unfinished.write_text(done.read_text(encoding="utf-8").replace('"run_id": "batch-', '"run_id": "late-'),
                          encoding="utf-8")
    os.utime(unfinished, ns=(1, 1))  # a different mtime from the first export, whatever the clock
    shutil.rmtree(root / "batch-a")
    res = export(root, db)
    assert (res.updated, res.removed) == (1, 15)
    assert count(db, "runs") == 32 and count(db, "log_files", "status <> 'complete'") == 0
    assert count(db, "steps", "log_file LIKE 'batch-a/%'") == 0  # deleting a log removes its rows


def _fill_macros(sql, batches):
    sql = re.sub(r"\$__timeFilter\(([^)]+)\)", r"\1 BETWEEN '2000-01-01' AND '2100-01-01'", sql)
    return sql.replace("$batch", ", ".join(f"'{b}'" for b in batches))


@needs_db
def test_every_dashboard_query_runs(db, runs_root):
    from benchpilot.metrics import export

    export(runs_root, db)
    batches = [r[0] for r in db.execute("SELECT DISTINCT batch FROM benchpilot.runs").fetchall()]
    results = {}
    for title, sql in queries():
        results[title] = db.execute(_fill_macros(sql, batches)).fetchall()
    assert results["Runs"] == [(46,)]
    assert results["Ended as the safety rules predict"][0][0] == 100
    assert results["Failed without a category"] == [(0,)]
    assert sum(n for _, n in results["How the runs ended"]) == 46
    assert len(results["Recent runs"]) == 46
    assert results["Logs not counted (unfinished or unreadable)"] == [
        ("chaos-a/unfinished.jsonl", "incomplete", "no run_done or run_failed line; the run did not finish")]
    machines = {row[0] for row in results["Retries, timeouts and aborts by machine"]}
    assert {"arm", "reader"} <= machines

