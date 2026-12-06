"""Do the run report's tests catch real bugs? Plant one bug at a time and see.

    python scripts\\check_report_tests.py

For each planted bug: copy the project to a temporary folder, change one line
of benchpilot/report.py, and run tests/test_report.py there. A good test suite
fails on every planted bug. Your own files are never changed.
Exit code 0 = every planted bug was caught.
"""

from __future__ import annotations

import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]

# (name, the exact text in report.py, what the bug replaces it with)
BUGS = [
    ("wrong denominator: success rate divides by every log, bad ones included",
     '"""Complete runs: the denominator of the success rate."""\n        return len(self.runs)',
     '"""Complete runs: the denominator of the success rate."""\n        return self.n_logs'),
    ("dropped category: runs with a category we don't know vanish",
     "return Counter(r.outcome for r in self.runs)",
     "return Counter(r.outcome for r in self.runs if r.outcome in KNOWN_OUTCOMES)"),
    ("dropped category: PREFLIGHT_FAILED left out of the failures",
     "return Counter({k: v for k, v in self.outcomes.items() if k != DONE})",
     'return Counter({k: v for k, v in self.outcomes.items() if k not in (DONE, "PREFLIGHT_FAILED")})'),
    ("mislabelled title: the chart no longer says 'simulated'",
     'CHART_TITLE = "BenchPilot: simulated runs"',
     'CHART_TITLE = "BenchPilot: runs"'),
    ("bad logs skipped silently instead of counted",
     "(report.runs if isinstance(item, RunSummary) else report.bad).append(item)",
     "if isinstance(item, RunSummary):\n            report.runs.append(item)"),
    ("median replaced by the mean",
     "StepStats(len(v), percentile(v, 50),",
     "StepStats(len(v), sum(v) / len(v),"),
    ("Wilson interval formula off (4n instead of 4n squared)",
     "z * z / (4 * n * n)",
     "z * z / (4 * n)"),
    ("a run with a cut-off last line counted as complete",
     "if i == len(lines) - 1 and records:",
     "if i == len(lines) - 1 and records and False:"),
]


def run_tests(folder: Path) -> tuple[int, str]:
    p = subprocess.run([sys.executable, "-m", "pytest", "tests/test_report.py", "-q", "-x",
                        "-p", "no:cacheprovider"], cwd=folder, capture_output=True, text=True)
    lines = [ln for ln in p.stdout.splitlines() if ln.strip()]
    failed = next((ln for ln in lines if ln.startswith("FAILED")), lines[-1] if lines else "")
    return p.returncode, failed


def main() -> int:
    with tempfile.TemporaryDirectory() as tmp:
        work = Path(tmp) / "project"
        for name in ("benchpilot", "tests", "plans", "protocols", "sim"):
            shutil.copytree(ROOT / name, work / name, ignore=shutil.ignore_patterns("__pycache__"))
        shutil.copy2(ROOT / "pyproject.toml", work / "pyproject.toml")
        report_py = work / "benchpilot" / "report.py"
        original = report_py.read_text(encoding="utf-8")

        code, _ = run_tests(work)
        if code != 0:
            print("The tests fail even without a planted bug; fix that first.")
            return 1
        print("Without planted bugs: tests pass.\n")

        survived = 0
        for name, before, after in BUGS:
            if original.count(before) != 1:
                print(f"SETUP PROBLEM  {name}: the text to change is not in report.py exactly once")
                survived += 1
                continue
            report_py.write_text(original.replace(before, after), encoding="utf-8")
            code, failed = run_tests(work)
            report_py.write_text(original, encoding="utf-8")
            if code != 0:
                print(f"CAUGHT    {name}\n          first failing test: {failed}")
            else:
                print(f"MISSED    {name}")
                survived += 1
        print()
        if survived:
            print(f"{survived} planted bug(s) were not caught.")
            return 1
        print(f"All {len(BUGS)} planted bugs were caught by the tests.")
        return 0


if __name__ == "__main__":
    sys.exit(main())
