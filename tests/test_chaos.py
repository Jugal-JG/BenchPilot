"""Milestone 2 "Done when": run the plan hundreds of times with random faults.

Every run must end DONE or FAILED with a category, match the outcome the
safety rules predict, finish within its time limit, never repeat a
non-retry-safe step, and (if DONE) leave the plate back in the hotel.
Set BENCHPILOT_CHAOS_RUNS to change the number of runs (default 400).
"""

import os

from benchpilot.chaos import run_chaos
from benchpilot.faults import FailureCategory

from conftest import read_log

RUNS = int(os.environ.get("BENCHPILOT_CHAOS_RUNS", "400"))


def test_random_faults_never_hang_and_always_end_with_a_category(plan, tmp_path):
    report = run_chaos(plan, runs=RUNS, seed=1000, rate=0.15, runs_dir=tmp_path)

    assert len(report.runs) == RUNS
    bad = report.bad_runs
    assert not bad, "\n".join(f"seed {r.seed}: {r.problems} faults={list(map(str, r.faults))}" for r in bad[:10])

    allowed = {"DONE"} | {c.value for c in FailureCategory}
    assert set(report.outcomes) <= allowed
    # the random faults actually exercised the interesting paths
    for must_see in ("DONE", "TIMEOUT", "PLATE_DROPPED", "DISCONNECTED", "DRIVER_ERROR", "PREFLIGHT_FAILED"):
        assert report.outcomes[must_see] > 0, f"no run ended {must_see}: {report.outcomes}"

    # every log is complete: starts with run_started and ends with run_done / run_failed
    for r in report.runs:
        records = read_log(r.log_path)
        assert records[0]["event"] == "run_started"
        assert records[-1]["event"] == ("run_done" if r.outcome == "DONE" else "run_failed")
