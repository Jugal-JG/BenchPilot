"""Run report: read every run log in a folder and summarise the simulated runs.

    python -m benchpilot.report runs\\batch-20261206-0530
    python -m benchpilot report runs\\batch-20261206-0530 --chart my_chart.png

Prints how many runs there were, the success rate with a 95% interval, how the
failed runs failed (by category), and how long each step took. Writes one chart
(PNG). Every number is a simulation number: the runs used simulated or stand-in
machines, and the failures came from faults we injected on purpose.

A log the report can't use is never skipped silently. It is counted and listed
as one of:
  incomplete  the run never wrote its last line (run_done / run_failed),
              e.g. the program was killed mid-run
  corrupt     unreadable: not text, a broken line, or lines that contradict
              each other
  unknown     a .jsonl file that is not a BenchPilot run log
Only complete runs count towards the success rate; the report also says what
the rate would be if every unusable log had been a failure.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from collections import Counter
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

from .faults import FailureCategory

DONE = "DONE"
NO_CATEGORY = "NO_CATEGORY"  # a run_failed line with no failure category (breaks a safety rule)
KNOWN_OUTCOMES = {DONE} | {c.value for c in FailureCategory}
Z95 = 1.959963984540054  # two-sided 95% for a normal distribution

CHART_TITLE = "BenchPilot: simulated runs"
CHART_NOTE = ("All runs are simulated (no real hardware). Faults were chosen and injected by us,\n"
              "so the failure rate shows our fault mix, not how real machines fail.")


# --- reading one log -------------------------------------------------------


@dataclass
class RunSummary:
    """One complete run, read from its log."""

    path: Path
    run_id: str
    plan: str
    outcome: str  # "DONE" or a failure category (as written in the log)
    failed_step: str | None
    duration_s: float | None
    qc_passed: bool | None
    step_durations: dict[str, float]  # step id -> seconds of computer time, for steps that finished OK
    sim_seconds: dict[str, float]  # step id -> simulated seconds (MuJoCo arm moves, centrifuge spins)
    scenario: str  # what was injected, e.g. "reader_read:transient:3" or "no fault"
    faults_injected: bool | None  # None: the log doesn't say (logs from before milestone 6)


@dataclass
class BadLog:
    path: Path
    kind: str  # "incomplete", "corrupt" or "unknown"
    reason: str


def _number(v: Any) -> bool:
    return isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)


def _scenario(first: dict[str, Any]) -> str:
    if isinstance(first.get("scenario"), str):
        return first["scenario"]
    faults = first.get("faults")
    if isinstance(faults, list):
        return " + ".join(str(f) for f in faults) if faults else "no fault"
    return "not recorded"


def read_run_log(path: str | Path) -> RunSummary | BadLog:
    """Read one .jsonl run log. Never raises for a bad file: returns a BadLog instead."""
    path = Path(path)
    try:
        text = path.read_bytes().decode("utf-8-sig")
    except OSError as exc:
        return BadLog(path, "corrupt", f"could not open the file ({exc.strerror or exc})")
    except UnicodeDecodeError:
        return BadLog(path, "corrupt", "not UTF-8 text")

    lines = [(n, line) for n, line in enumerate(text.splitlines(), start=1) if line.strip()]
    if not lines:
        return BadLog(path, "corrupt", "empty file")

    records: list[dict[str, Any]] = []
    for i, (n, line) in enumerate(lines):
        try:
            rec = json.loads(line)
        except ValueError:
            rec = None
        if not isinstance(rec, dict):
            if i == len(lines) - 1 and records:
                # the last line was cut off mid-write: the run didn't finish its log
                return BadLog(path, "incomplete", f"last line ({n}) is cut off; the run did not finish")
            return BadLog(path, "corrupt", f"line {n} is not a JSON object")
        records.append(rec)

    first = records[0]
    if "event" not in first or "run_id" not in first:
        return BadLog(path, "unknown", "not a BenchPilot run log (no 'event' and 'run_id' fields)")
    if first["event"] != "run_started":
        return BadLog(path, "corrupt", f"first line is '{first['event']}', expected 'run_started'")
    run_ids = {r.get("run_id") for r in records}
    if len(run_ids) != 1:
        return BadLog(path, "corrupt", "lines from more than one run in one file")
    if any(not isinstance(r.get("event"), str) for r in records):
        return BadLog(path, "corrupt", "a line has no 'event' name")

    ends = [i for i, r in enumerate(records) if r["event"] in ("run_done", "run_failed")]
    if not ends:
        return BadLog(path, "incomplete", "no run_done or run_failed line; the run did not finish")
    if len(ends) > 1:
        return BadLog(path, "corrupt", "more than one run_done / run_failed line")
    if ends[0] != len(records) - 1:
        return BadLog(path, "corrupt", "lines after the run's last line")
    end = records[-1]

    if end["event"] == "run_done":
        outcome, failed_step = DONE, None
    else:
        cat = end.get("failure_category")
        outcome = cat if isinstance(cat, str) and cat else NO_CATEGORY
        failed_step = end.get("step_id")

    steps: dict[str, float] = {}
    sim: dict[str, float] = {}
    for r in records:
        if r["event"] != "step_ok":
            continue
        d, sid = r.get("duration_s"), r.get("step_id")
        if not isinstance(sid, str) or not _number(d) or d < 0:
            return BadLog(path, "corrupt", f"step_ok line with a bad step id or duration ({sid!r}, {d!r})")
        steps[sid] = float(d)
        data = r.get("data")
        if isinstance(data, dict) and _number(data.get("sim_seconds")) and data["sim_seconds"] >= 0:
            sim[sid] = float(data["sim_seconds"])

    duration = end.get("duration_s")
    return RunSummary(
        path=path,
        run_id=str(first["run_id"]),
        plan=str(first.get("plan", "?")),
        outcome=outcome,
        failed_step=failed_step if isinstance(failed_step, str) else None,
        duration_s=float(duration) if _number(duration) else None,
        qc_passed=end.get("qc_passed") if isinstance(end.get("qc_passed"), bool) else None,
        step_durations=steps,
        sim_seconds=sim,
        scenario=_scenario(first),
        faults_injected=bool(first["faults"]) if isinstance(first.get("faults"), list) else None,
    )


# --- statistics --------------------------------------------------------------


def wilson_interval(successes: int, n: int, z: float = Z95) -> tuple[float, float] | None:
    """Wilson score interval for a success rate. Better than 'rate +/- 2 SE' for
    small n or rates near 0% or 100% (it never goes below 0 or above 1). None if n == 0."""
    if n <= 0:
        return None
    if not 0 <= successes <= n:
        raise ValueError(f"successes={successes} must be between 0 and n={n}")
    p = successes / n
    denom = 1 + z * z / n
    centre = (p + z * z / (2 * n)) / denom
    half = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / denom
    lo = 0.0 if successes == 0 else max(0.0, centre - half)
    hi = 1.0 if successes == n else min(1.0, centre + half)  # exact ends, no rounding dust
    return lo, hi


def percentile(values: list[float], q: float) -> float:
    """Linear interpolation between sorted values (the common 'type 7' rule).
    percentile(v, 50) is the median."""
    if not values:
        raise ValueError("no values")
    s = sorted(values)
    pos = (len(s) - 1) * q / 100
    lo = math.floor(pos)
    hi = min(lo + 1, len(s) - 1)
    return s[lo] + (s[hi] - s[lo]) * (pos - lo)


@dataclass
class StepStats:
    n: int
    median: float
    p25: float
    p75: float
    min: float
    max: float


# --- the report --------------------------------------------------------------


@dataclass
class Report:
    folder: Path
    runs: list[RunSummary] = field(default_factory=list)
    bad: list[BadLog] = field(default_factory=list)

    @property
    def n_logs(self) -> int:
        return len(self.runs) + len(self.bad)

    @property
    def n_runs(self) -> int:
        """Complete runs: the denominator of the success rate."""
        return len(self.runs)

    @property
    def n_done(self) -> int:
        return sum(1 for r in self.runs if r.outcome == DONE)

    @property
    def success_rate(self) -> float | None:
        return self.n_done / self.n_runs if self.n_runs else None

    @property
    def interval(self) -> tuple[float, float] | None:
        return wilson_interval(self.n_done, self.n_runs)

    @property
    def outcomes(self) -> Counter[str]:
        """How every complete run ended: DONE or its failure category."""
        return Counter(r.outcome for r in self.runs)

    @property
    def failures(self) -> Counter[str]:
        return Counter({k: v for k, v in self.outcomes.items() if k != DONE})

    @property
    def bad_counts(self) -> Counter[str]:
        return Counter(b.kind for b in self.bad)

    @property
    def unrecognised_categories(self) -> list[str]:
        return sorted(k for k in self.outcomes if k not in KNOWN_OUTCOMES)

    def injected_counts(self) -> tuple[int, int, int]:
        """(runs with faults injected, runs with none, runs whose log doesn't say)"""
        flags = [r.faults_injected for r in self.runs]
        return flags.count(True), flags.count(False), flags.count(None)

    def injected_line(self) -> str:
        yes, no, unknown = self.injected_counts()
        text = f"Faults injected on purpose in {yes} of {self.n_runs} runs; {no} had no fault"
        return text + (f"; {unknown} logs don't say." if unknown else ".")

    @property
    def qc_failed_done(self) -> int:
        return sum(1 for r in self.runs if r.outcome == DONE and r.qc_passed is False)

    def by_scenario(self) -> dict[str, Counter[str]]:
        out: dict[str, Counter[str]] = {}
        for r in self.runs:
            out.setdefault(r.scenario, Counter())[r.outcome] += 1
        return dict(sorted(out.items()))

    def step_values(self, simulated: bool = False) -> dict[str, list[float]]:
        """Per step: its durations in the runs where it finished OK, steps in the order
        they first appear. simulated=True: the simulated seconds instead (MuJoCo arm, centrifuge)."""
        values: dict[str, list[float]] = {}
        for r in self.runs:
            for sid, d in (r.sim_seconds if simulated else r.step_durations).items():
                values.setdefault(sid, []).append(d)
        return values

    def step_stats(self, simulated: bool = False) -> dict[str, StepStats]:
        values = self.step_values(simulated)
        return {
            sid: StepStats(len(v), percentile(v, 50), percentile(v, 25), percentile(v, 75), min(v), max(v))
            for sid, v in values.items()
        }


def build_report(folder: str | Path) -> Report:
    """Read every *.jsonl file in the folder and its subfolders."""
    folder = Path(folder)
    report = Report(folder)
    for path in sorted(folder.rglob("*.jsonl")):
        if not path.is_file():
            continue
        item = read_run_log(path)
        (report.runs if isinstance(item, RunSummary) else report.bad).append(item)
    return report


def _pct(x: float) -> str:
    return f"{100 * x:.1f}%"


def format_report(rep: Report) -> str:
    out: list[str] = []
    add = out.append
    add("BenchPilot run report: SIMULATED runs only")
    add(f"Folder: {rep.folder}")
    add("Every number here comes from simulated runs. Faults were injected on purpose, chosen by us,")
    add("so the failure rate shows our fault mix, not how often real equipment fails.")
    add("")
    bc = rep.bad_counts
    add(f"Logs found: {rep.n_logs}  ({rep.n_runs} complete runs, {bc['incomplete']} incomplete, "
        f"{bc['corrupt']} corrupt, {bc['unknown']} not BenchPilot logs)")
    if rep.n_runs == 0:
        add("No complete runs, so there is no success rate to show.")
    else:
        lo, hi = rep.interval  # type: ignore[misc]
        add(f"Success rate (run reached DONE): {rep.n_done} of {rep.n_runs} = {_pct(rep.success_rate)}  "
            f"(Wilson 95% interval {_pct(lo)} to {_pct(hi)}, from {rep.n_runs} runs)")
        if rep.bad:
            worst = rep.n_done / rep.n_logs
            add(f"  The {len(rep.bad)} unusable log(s) are not in this rate. If every one had been a failure: "
                f"{rep.n_done} of {rep.n_logs} = {_pct(worst)}.")
        if rep.injected_counts()[0]:
            add("  The interval treats runs as independent random draws. With faults picked from a fixed menu,")
            add("  the rate is mostly set by that menu, so it says little about BenchPilot itself.")
        add(rep.injected_line())
        add(f"DONE runs whose plate failed its volume check: {rep.qc_failed_done} of {rep.n_done}")
        add("")
        add("How the runs ended:")
        for outcome, n in sorted(rep.outcomes.items(), key=lambda kv: (kv[0] != DONE, -kv[1], kv[0])):
            add(f"  {outcome:<22}{n:>5}  ({_pct(n / rep.n_runs)})")
        if rep.unrecognised_categories:
            add(f"  Not a category this version knows: {', '.join(rep.unrecognised_categories)}")
        if NO_CATEGORY in rep.outcomes:
            add(f"  {NO_CATEGORY}: the run failed without saying why. That breaks a safety rule; look at those logs.")
        add("")
        add("What was injected, and how those runs ended:")
        for scen, c in rep.by_scenario().items():
            ends = ", ".join(f"{k} {v}" for k, v in sorted(c.items(), key=lambda kv: (kv[0] != DONE, kv[0])))
            add(f"  {scen:<44}{sum(c.values()):>4} runs: {ends}")
        add("")
        stats = rep.step_stats()
        add("Step durations, only the times a step finished OK (seconds of computer time, simulated machines):")
        add(f"  {'step':<22}{'n':>5}{'median':>10}   {'middle half (p25 to p75)':<26}{'min to max'}")
        for sid, s in stats.items():
            add(f"  {sid:<22}{s.n:>5}{s.median:>10.3f}   {s.p25:>9.3f} to {s.p75:<12.3f}{s.min:.3f} to {s.max:.3f}")
        sim = rep.step_stats(simulated=True)
        if sim:
            add("")
            add("Arm moves in MuJoCo's simulated time (how long the move takes in the physics, not on a real arm):")
            add(f"  {'step':<22}{'n':>5}{'median':>10}   {'middle half (p25 to p75)':<26}{'min to max'}")
            for sid, s in sim.items():
                add(f"  {sid:<22}{s.n:>5}{s.median:>10.2f}   {s.p25:>9.2f} to {s.p75:<12.2f}{s.min:.2f} to {s.max:.2f}")
    if rep.bad:
        add("")
        add("Logs the report could not use:")
        for b in rep.bad:
            add(f"  {b.kind:<11} {b.path}: {b.reason}")
    return "\n".join(out)


# --- the chart -------------------------------------------------------------

_BLUE, _GREY, _TEXT, _TEXT2 = "#257de0", "#9c9c9c", "#191919", "#666666"


def write_chart(rep: Report, path: str | Path) -> Path:
    """One PNG: how the runs ended (left) and step durations (right), titled 'simulated'."""
    import matplotlib

    matplotlib.use("Agg")  # draw to a file, no window
    import matplotlib.pyplot as plt
    import matplotlib.ticker

    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    sim_values = rep.step_values(simulated=True)
    if sim_values:
        fig, (ax1, ax2, ax3) = plt.subplots(1, 3, figsize=(17, 6.2), gridspec_kw={"width_ratios": [1, 1.25, 1]})
    else:
        fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(13, 6.2), gridspec_kw={"width_ratios": [1, 1.25]})
        ax3 = None
    fig.patch.set_facecolor("white")
    fig.suptitle(CHART_TITLE, fontsize=15, fontweight="bold", color=_TEXT, x=0.01, ha="left", y=0.985)
    note = CHART_NOTE + ("\n" + rep.injected_line() if rep.n_runs else "")
    fig.text(0.01, 0.885, note, fontsize=10, color=_TEXT2, ha="left", va="bottom")

    # left: how the runs ended
    items = sorted(rep.outcomes.items(), key=lambda kv: (kv[0] != DONE, -kv[1], kv[0]))
    labels = [k for k, _ in items][::-1]
    counts = [v for _, v in items][::-1]
    colors = [_BLUE if k == DONE else _GREY for k in labels]
    ax1.barh(labels, counts, color=colors, height=0.6)
    for y, n in enumerate(counts):
        ax1.text(n, y, f" {n}", va="center", fontsize=9, color=_TEXT)
    if rep.n_runs:
        lo, hi = rep.interval  # type: ignore[misc]
        sub = (f"Reached DONE: {rep.n_done} of {rep.n_runs} = {_pct(rep.success_rate)}\n"
               f"Wilson 95% interval {_pct(lo)} to {_pct(hi)}")
    else:
        sub = "No complete runs"
    ax1.set_title(f"How the simulated runs ended\n{sub}", fontsize=10.5, color=_TEXT, loc="left")
    ax1.set_xlabel("number of runs", color=_TEXT2)
    ax1.set_xlim(0, max(counts or [1]) * 1.15)
    ax1.xaxis.set_major_locator(matplotlib.ticker.MaxNLocator(integer=True))  # whole runs only

    _boxes(ax2, rep.step_values(),
           "Step durations when the step finished OK\n(box = middle half, blue line = median)",
           "seconds of computer time (the OT-2 and reader are instant stand-ins)")
    if ax3 is not None:
        _boxes(ax3, sim_values, "Arm moves in MuJoCo's simulated time\n(physics time, not a real arm)",
               "simulated seconds")

    for ax in [a for a in (ax1, ax2, ax3) if a is not None]:
        for side in ("top", "right"):
            ax.spines[side].set_visible(False)
        ax.tick_params(colors=_TEXT2, labelsize=9)
        ax.grid(axis="x", color="#e6e6e6", linewidth=0.8)
        ax.set_axisbelow(True)

    bc = rep.bad_counts
    foot = (f"{rep.n_logs} logs read from {rep.folder.name or rep.folder}: {rep.n_runs} complete runs, "
            f"{bc['incomplete']} incomplete, {bc['corrupt']} corrupt, {bc['unknown']} not BenchPilot logs "
            f"(only complete runs are counted).")
    fig.text(0.01, 0.01, foot, fontsize=8.5, color=_TEXT2, ha="left", va="bottom")
    fig.tight_layout(rect=(0, 0.04, 1, 0.87))
    # the title and note also go inside the PNG file, so a test (or anyone) can read them
    fig.savefig(path, dpi=130, metadata={"Title": CHART_TITLE, "Description": CHART_NOTE})
    plt.close(fig)
    return path


def _boxes(ax, values: dict[str, list[float]], title: str, xlabel: str) -> None:
    names = list(values)[::-1]
    if names:
        ax.boxplot([values[n] for n in names], vert=False, widths=0.5, showfliers=True,
                   medianprops={"color": _BLUE, "linewidth": 2},
                   boxprops={"color": _TEXT2}, whiskerprops={"color": _TEXT2}, capprops={"color": _TEXT2},
                   flierprops={"marker": "o", "markersize": 3, "markeredgecolor": _GREY})
        ax.set_yticks(range(1, len(names) + 1), [f"{n} (n={len(values[n])})" for n in names])
    ax.set_title(title, fontsize=10.5, color=_TEXT, loc="left")
    ax.set_xlabel(xlabel, color=_TEXT2)
    ax.set_xlim(left=0)  # start at zero so small differences don't look big


# --- command line ----------------------------------------------------------


def add_arguments(p: argparse.ArgumentParser) -> None:
    p.add_argument("folder", nargs="?", default="runs",
                   help="folder of run logs; subfolders are read too (default: runs)")
    p.add_argument("--chart", default=None, help="where to save the chart PNG (default: FOLDER/report.png)")
    p.add_argument("--no-chart", action="store_true", help="print the report only")


def run_report(args: argparse.Namespace) -> int:
    folder = Path(args.folder)
    if not folder.is_dir():
        print(f"error: '{folder}' is not a folder", file=sys.stderr)
        return 2
    rep = build_report(folder)
    print(format_report(rep))
    if rep.n_logs == 0:
        print("\nNo .jsonl logs found; no chart written.")
        return 1
    if not args.no_chart and rep.n_runs:
        chart = write_chart(rep, args.chart or folder / "report.png")
        print(f"\nChart: {chart}")
    return 0


def main(argv: list[str] | None = None) -> int:
    p = argparse.ArgumentParser(prog="python -m benchpilot.report",
                                description="Summarise simulated BenchPilot run logs")
    add_arguments(p)
    return run_report(p.parse_args(argv))


if __name__ == "__main__":
    sys.exit(main())
