"""Milestone 6: the run report, checked on hand-made logs with known answers.

Every log here is written by hand below, so we know exactly what the report
must say: counts, the success rate and its interval, failures by category,
step durations, and how bad logs are counted. scripts/check_report_tests.py
plants bugs in benchpilot/report.py and checks that these tests catch each one.
"""

import json
import math
from collections import Counter

import pytest

from benchpilot.batch import DEFAULT_MENU, run_batch, schedule
from benchpilot.drivers import make_fake_drivers
from benchpilot.orchestrator import Orchestrator
from benchpilot.report import (CHART_NOTE, CHART_TITLE, NO_CATEGORY, BadLog, RunSummary, build_report,
                               format_report, main, percentile, read_run_log, wilson_interval, write_chart)

from conftest import read_log


# --- hand-made logs ----------------------------------------------------------


def rec(run_id, event, **fields):
    r = {"ts": "2026-12-06T00:00:00.000+00:00", "run_id": run_id, "step_id": None, "event": event,
         "duration_s": None, "state": "RUNNING"}
    r.update(fields)
    return json.dumps(r)


def write_run(folder, name, outcome, steps=None, faults=None, sim=None, qc_passed=True):
    """A complete run log. outcome: "DONE" or a failure category."""
    started = {"plan": "water_run", "steps": 7}
    if faults is not None:
        started["faults"] = faults
    lines = [rec(name, "run_started", state="IDLE", **started)]
    for sid, d in (steps or {}).items():
        data = {"sim_seconds": sim[sid]} if sim and sid in sim else {}
        lines.append(rec(name, "step_started", step_id=sid))
        lines.append(rec(name, "step_ok", step_id=sid, duration_s=d, attempts=1, data=data))
    if outcome == "DONE":
        lines.append(rec(name, "run_done", state="DONE", duration_s=2.5, qc_passed=qc_passed))
    else:
        # a failed attempt's duration must NOT count as a step duration
        lines.append(rec(name, "step_failed", step_id="broken_step", duration_s=99.0))
        lines.append(rec(name, "run_failed", state="FAILED", step_id="broken_step", duration_s=3.0,
                         failure_category=outcome, error="made up"))
    path = folder / f"{name}.jsonl"
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")
    return path


@pytest.fixture
def ten_runs(tmp_path):
    """5 DONE, 2 TIMEOUT, 1 PLATE_DROPPED, 1 PREFLIGHT_FAILED, 1 DRIVER_ERROR."""
    outcomes = ["DONE"] * 5 + ["TIMEOUT", "TIMEOUT", "PLATE_DROPPED", "PREFLIGHT_FAILED", "DRIVER_ERROR"]
    for i, o in enumerate(outcomes):
        write_run(tmp_path, f"run-{i:02d}", o, faults=[] if o == "DONE" else ["x:hang"])
    return tmp_path


# --- counts, rate, categories ---------------------------------------------


def test_counts_rate_and_categories(ten_runs):
    rep = build_report(ten_runs)
    assert rep.n_logs == 10
    assert rep.n_runs == 10
    assert rep.n_done == 5
    assert rep.success_rate == 0.5
    assert rep.outcomes == Counter({"DONE": 5, "TIMEOUT": 2, "PLATE_DROPPED": 1,
                                    "PREFLIGHT_FAILED": 1, "DRIVER_ERROR": 1})
    assert rep.failures == Counter({"TIMEOUT": 2, "PLATE_DROPPED": 1, "PREFLIGHT_FAILED": 1, "DRIVER_ERROR": 1})
    assert sum(rep.failures.values()) + rep.n_done == rep.n_runs
    assert rep.injected_counts() == (5, 5, 0)
    assert not rep.bad

    text = format_report(rep)
    assert "Success rate (run reached DONE): 5 of 10 = 50.0%" in text
    assert "Wilson 95% interval 23.7% to 76.3%, from 10 runs" in text
    for line in ("DONE                      5", "TIMEOUT                   2", "PLATE_DROPPED             1",
                 "PREFLIGHT_FAILED          1", "DRIVER_ERROR              1"):
        assert line in text
    assert "Faults injected on purpose in 5 of 10 runs; 5 had no fault." in text


def test_wilson_interval_known_values():
    lo, hi = wilson_interval(5, 10)
    assert lo == pytest.approx(0.2366, abs=1e-4) and hi == pytest.approx(0.7634, abs=1e-4)
    lo, hi = wilson_interval(0, 10)  # 0 successes: lower end is 0, upper end is not
    assert lo == 0.0 and hi == pytest.approx(0.2775, abs=1e-4)
    lo, hi = wilson_interval(10, 10)
    assert lo == pytest.approx(0.7225, abs=1e-4) and hi == 1.0
    lo, hi = wilson_interval(45, 50)
    assert lo == pytest.approx(0.7864, abs=1e-4) and hi == pytest.approx(0.9565, abs=1e-4)
    assert wilson_interval(0, 0) is None
    with pytest.raises(ValueError):
        wilson_interval(11, 10)
    # more runs, narrower interval
    assert wilson_interval(500, 1000)[1] - wilson_interval(500, 1000)[0] < wilson_interval(5, 10)[1] - wilson_interval(5, 10)[0]


def test_unknown_and_missing_categories_are_kept_not_dropped(tmp_path):
    write_run(tmp_path, "a", "DONE")
    write_run(tmp_path, "b", "LASER_ON_FIRE")  # a category this version doesn't know
    write_run(tmp_path, "c", "")  # failed without a category
    rep = build_report(tmp_path)
    assert rep.n_runs == 3
    assert rep.outcomes == Counter({"DONE": 1, "LASER_ON_FIRE": 1, NO_CATEGORY: 1})
    assert rep.unrecognised_categories == ["LASER_ON_FIRE", NO_CATEGORY]
    text = format_report(rep)
    assert "LASER_ON_FIRE" in text and "Not a category this version knows" in text
    assert "failed without saying why" in text


def test_qc_failure_is_reported_but_still_done(tmp_path):
    write_run(tmp_path, "a", "DONE", qc_passed=False)
    write_run(tmp_path, "b", "DONE", qc_passed=True)
    rep = build_report(tmp_path)
    assert rep.n_done == 2 and rep.qc_failed_done == 1
    assert "DONE runs whose plate failed its volume check: 1 of 2" in format_report(rep)


# --- step durations ----------------------------------------------------------


def test_step_durations_median_and_spread(tmp_path):
    for i, d in enumerate([10.0, 1.0, 3.0, 4.0]):  # unsorted and skewed: mean 4.5, median 3.5
        steps = {"alpha": d}
        if i == 0:
            steps["beta"] = 5.0  # only one run has this step
        write_run(tmp_path, f"r{i}", "DONE" if i % 2 else "TIMEOUT", steps=steps,
                  sim={"alpha": 10.0 + i})
    rep = build_report(tmp_path)
    s = rep.step_stats()
    assert list(s) == ["alpha", "beta"]
    a = s["alpha"]
    assert (a.n, a.median, a.p25, a.p75, a.min, a.max) == (4, 3.5, 2.5, 5.5, 1.0, 10.0)
    b = s["beta"]
    assert (b.n, b.median, b.p25, b.p75, b.min, b.max) == (1, 5.0, 5.0, 5.0, 5.0, 5.0)
    assert "broken_step" not in s  # failed attempts are not step durations
    sim = rep.step_stats(simulated=True)["alpha"]
    assert (sim.n, sim.median, sim.min, sim.max) == (4, 11.5, 10.0, 13.0)
    text = format_report(rep)
    assert "  alpha                     4     3.500" in text
    assert "Arm moves in MuJoCo's simulated time" in text


def test_percentile_rule():
    assert percentile([1, 2, 3, 4], 50) == 2.5
    assert percentile([7], 25) == 7
    assert percentile([0, 10], 25) == 2.5
    assert percentile([3, 1, 2], 100) == 3
    with pytest.raises(ValueError):
        percentile([], 50)


# --- bad logs: counted and listed, never silently skipped, never a crash -----


def _complete(path):
    """Text of a good log, for building broken variants."""
    return path.read_text(encoding="utf-8").splitlines()


@pytest.mark.parametrize("name, make, kind, reason", [
    ("empty", lambda good: b"", "corrupt", "empty file"),
    ("blank_lines", lambda good: b"\n\n  \n", "corrupt", "empty file"),
    ("binary", lambda good: b"\xff\xfe\x00\x81garbage", "corrupt", "not UTF-8"),
    ("bad_middle_line", lambda good: "\n".join(good[:2] + ["{not json"] + good[2:]).encode(), "corrupt", "line 3"),
    ("json_but_not_object", lambda good: "\n".join(good[:1] + ["[1, 2]"] + good[1:]).encode(), "corrupt", "line 2"),
    ("cut_off_last_line", lambda good: ("\n".join(good[:-1]) + "\n" + good[-1][:25]).encode(),
     "incomplete", "cut off"),
    ("no_end_line", lambda good: "\n".join(good[:-1]).encode(), "incomplete", "did not finish"),
    ("two_end_lines", lambda good: "\n".join(good + good[-1:]).encode(), "corrupt", "more than one"),
    ("line_after_end", lambda good: "\n".join(good + good[1:2]).encode(), "corrupt", "after the run's last"),
    ("mixed_runs", lambda good: "\n".join(good[:-1] + [good[-1].replace('"r"', '"other"')]).encode(),
     "corrupt", "more than one run"),
    ("starts_mid_run", lambda good: "\n".join(good[1:]).encode(), "corrupt", "expected 'run_started'"),
    ("other_program", lambda good: b'{"level": "info", "msg": "hello"}\n', "unknown", "not a BenchPilot"),
    ("negative_duration", lambda good: "\n".join(
        [g.replace('"duration_s": 1.0', '"duration_s": -1.0') for g in good]).encode(), "corrupt", "bad step"),
    ("text_duration", lambda good: "\n".join(
        [g.replace('"duration_s": 1.0', '"duration_s": "soon"') for g in good]).encode(), "corrupt", "bad step"),
])
def test_each_kind_of_bad_log(tmp_path, name, make, kind, reason):
    src = tmp_path / "src"
    src.mkdir()
    good = _complete(write_run(src, "r", "DONE", steps={"s1": 1.0}))
    folder = tmp_path / "logs"
    folder.mkdir()
    path = folder / f"{name}.jsonl"
    path.write_bytes(make(good))
    item = read_run_log(path)
    assert isinstance(item, BadLog), item
    assert item.kind == kind
    assert reason in item.reason
    rep = build_report(folder)  # and the report as a whole doesn't crash on it
    assert rep.n_runs == 0 and rep.n_logs == 1 and rep.bad_counts[kind] == 1
    text = format_report(rep)
    assert name in text and kind in text


def test_bad_logs_are_counted_and_not_in_the_rate(ten_runs):
    (ten_runs / "corrupt.jsonl").write_text("{oops\n", encoding="utf-8")
    good = _complete(ten_runs / "run-00.jsonl")
    (ten_runs / "unfinished.jsonl").write_text("\n".join(good[:1]) + "\n", encoding="utf-8")
    (ten_runs / "sub").mkdir()
    (ten_runs / "sub" / "other.jsonl").write_text('{"msg": "not ours"}\n', encoding="utf-8")
    write_run(ten_runs / "sub", "run-sub", "DONE")  # subfolders are read too
    (ten_runs / "notes.txt").write_text("not a log", encoding="utf-8")  # not .jsonl: not read

    rep = build_report(ten_runs)
    assert rep.n_logs == 14
    assert rep.n_runs == 11  # the denominator: complete runs only
    assert rep.n_done == 6
    assert rep.success_rate == pytest.approx(6 / 11)
    assert rep.bad_counts == Counter({"corrupt": 1, "incomplete": 1, "unknown": 1})
    text = format_report(rep)
    assert "Logs found: 14  (11 complete runs, 1 incomplete, 1 corrupt, 1 not BenchPilot logs)" in text
    assert "6 of 11 = 54.5%" in text
    assert "If every one had been a failure: 6 of 14 = 42.9%" in text
    for name in ("corrupt.jsonl", "unfinished.jsonl", "other.jsonl"):
        assert name in text


def test_unreadable_file_does_not_crash(tmp_path):
    folder = tmp_path / "logs"
    folder.mkdir()
    (folder / "a_folder_named_like_a_log.jsonl").mkdir()  # not a file: ignored
    write_run(folder, "r", "DONE")
    rep = build_report(folder)
    assert rep.n_logs == 1 and rep.n_runs == 1
    missing = read_run_log(folder / "does_not_exist.jsonl")
    assert isinstance(missing, BadLog) and missing.kind == "corrupt"


# --- the chart and the command ---------------------------------------------


def test_chart_is_titled_simulated(ten_runs, tmp_path):
    assert "simulated" in CHART_TITLE.lower()
    assert "injected" in CHART_NOTE and "not how real machines fail" in CHART_NOTE
    rep = build_report(ten_runs)
    png = write_chart(rep, tmp_path / "out" / "chart.png")
    data = png.read_bytes()
    assert data[:8] == b"\x89PNG\r\n\x1a\n"
    # the title and the note are also stored inside the PNG file, so we can check them
    assert b"Title\x00" + CHART_TITLE.encode() in data
    assert b"injected" in data


def test_command_line(ten_runs, tmp_path, capsys):
    assert main([str(ten_runs)]) == 0
    out = capsys.readouterr().out
    assert out.startswith("BenchPilot run report: SIMULATED runs only")
    assert (ten_runs / "report.png").is_file()
    assert main([str(ten_runs), "--chart", str(tmp_path / "c.png")]) == 0
    assert (tmp_path / "c.png").is_file()

    empty = tmp_path / "empty"
    empty.mkdir()
    assert main([str(empty)]) == 1
    assert "No .jsonl logs found" in capsys.readouterr().out
    assert main([str(tmp_path / "nope")]) == 2


# --- the batch and the real log format -------------------------------------


def test_run_info_is_written_to_the_log(fast_plan, tmp_path):
    orch = Orchestrator(fast_plan, make_fake_drivers(time_scale=0.0), runs_dir=tmp_path,
                        run_info={"simulated": True, "faults": []})
    result = orch.run()
    first = read_log(result.log_path)[0]
    assert first["event"] == "run_started" and first["simulated"] is True and first["faults"] == []


def test_schedule_is_an_exact_seeded_mix():
    order = schedule(45, seed=0)
    counts = Counter(label for label, _ in order)
    assert counts["no fault"] == 12  # 4 of every 15
    assert all(n == 3 for label, n in counts.items() if label != "no fault")
    assert len(counts) == len(set(DEFAULT_MENU))
    assert order == schedule(45, seed=0)
    assert order != schedule(45, seed=1)
    assert Counter(schedule(45, seed=1)) == Counter(order)  # the seed changes the order only


def test_batch_then_report(plan, tmp_path):
    results = run_batch(plan, runs=15, seed=3, arm="fake", runs_dir=tmp_path)
    assert [r.outcome for r in results] == [r.expected for r in results]
    rep = build_report(tmp_path)
    assert rep.n_logs == 15 and rep.n_runs == 15 and not rep.bad
    # 4 runs with no fault, plus the two faults the safety rules survive (one retried read,
    # one 'busy' answer at preflight), reach DONE
    assert rep.n_done == 6
    assert rep.injected_counts() == (11, 4, 0)
    assert rep.outcomes == Counter({"DONE": 6, "TIMEOUT": 3, "DRIVER_ERROR": 2, "PREFLIGHT_FAILED": 2,
                                    "DISCONNECTED": 1, "PLATE_DROPPED": 1})
    assert math.isclose(rep.success_rate, 0.4)
    assert all(isinstance(r, RunSummary) for r in rep.runs)
