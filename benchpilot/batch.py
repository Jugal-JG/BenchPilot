"""Batch: run a plan many times with a fixed, chosen mix of faults, for the run report.

    python -m benchpilot batch plans/water_run.yaml --runs 45 --seed 0

Unlike `chaos` (random faults, checks the safety rules), a batch uses a fixed
menu of scenarios that we chose: some runs with no fault, and one run of each
fault scenario per round. The seed only shuffles the order. So the share of
failed runs in a batch is set by this menu, not found in nature. The report and
its chart say so.

All machines are simulated: the arm is the MuJoCo SO-101 (or the fake arm),
and the OT-2 and the plate reader are instant stand-ins (faults can't be
injected into Opentrons' own simulator). Step timeouts are shortened so a
'hang' fault takes seconds, not minutes.
"""

from __future__ import annotations

import random
import time
from collections import Counter
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path

from .drivers import make_fake_drivers
from .faults import Fault, FaultInjector, parse_fault, predict_outcome, validate_faults
from .orchestrator import CallTimeout, Orchestrator, RunState, call_with_timeout
from .plan import Plan

# (label, faults). Written for plans/water_run.yaml; checked against the plan before running.
# "no fault" appears 4 times, so in every round of 15 runs, 4 have nothing injected.
NO_FAULT = ("no fault", ())
DEFAULT_MENU: tuple[tuple[str, tuple[str, ...]], ...] = (
    NO_FAULT, NO_FAULT, NO_FAULT, NO_FAULT,
    ("reader read fails once, then retried", ("reader_read:transient",)),
    ("reader read fails 3 times", ("reader_read:transient:3",)),
    ("reader busy once at preflight", ("reader:status_glitch",)),
    ("reader busy 3 times at preflight", ("reader:status_glitch:3",)),
    ("OT-2 won't connect", ("ot2:connect_fail",)),
    ("OT-2 protocol hangs", ("ot2_run_protocol:hang",)),
    ("reader tray errors", ("reader_open_tray:error",)),
    ("arm loses contact (1st move)", ("arm_hotel_to_ot2:disconnect",)),
    ("arm drops plate (2nd move)", ("arm_ot2_to_reader:drop_plate",)),
    ("arm hangs (3rd move)", ("arm_reader_to_hotel:hang",)),
    ("read hangs, and reader abort hangs", ("reader_read:hang", "reader:abort_hang")),
)


@dataclass
class BatchRun:
    index: int
    scenario: str
    faults: list[Fault]
    expected: str
    outcome: str
    log_path: Path | None


def schedule(runs: int, seed: int, menu=DEFAULT_MENU) -> list[tuple[str, tuple[str, ...]]]:
    """Run i gets menu entry i mod len(menu); then the order is shuffled with the seed.
    So the mix is exact (not random) and the same seed gives the same batch."""
    order = [menu[i % len(menu)] for i in range(runs)]
    random.Random(seed).shuffle(order)
    return order


def run_batch(
    plan: Plan,
    *,
    runs: int = 45,
    seed: int = 0,
    arm: str = "mujoco",
    step_timeout_s: float | None = None,
    abort_timeout_s: float = 0.25,
    runs_dir: str | Path = "runs/batch",
    menu=DEFAULT_MENU,
    echo_progress: bool = False,
) -> list[BatchRun]:
    if arm not in ("fake", "mujoco"):
        raise ValueError(f"unknown arm '{arm}' (choose fake or mujoco)")
    if step_timeout_s is None:
        step_timeout_s = 3.0 if arm == "mujoco" else 0.25
    fast_plan = plan.with_timing(timeout_s=step_timeout_s, retry_delay_s=0.0)
    for label, texts in menu:
        try:
            validate_faults(fast_plan, [parse_fault(t) for t in texts])
        except ValueError as exc:
            raise ValueError(f"the batch fault menu doesn't fit plan '{plan.name}' "
                             f"(it is written for water_run): {label}: {exc}") from None

    batch_name = Path(runs_dir).name
    results: list[BatchRun] = []
    for i, (label, texts) in enumerate(schedule(runs, seed, menu)):
        faults = [parse_fault(t) for t in texts]
        injector = FaultInjector(faults)
        drivers = make_fake_drivers(time_scale=0.0, faults=injector)
        if arm == "mujoco":
            from .drivers.mujoco_arm import MujocoArm

            drivers["arm"] = MujocoArm("arm", world=drivers["ot2"].world, faults=injector)
            drivers["arm"].build()  # build the physics before the run's clock starts
        expected = predict_outcome(fast_plan, faults, {n: d.retry_safe_actions for n, d in drivers.items()})
        expected_s = expected.value if expected else "DONE"
        info = {
            "simulated": True,
            "batch": batch_name,
            "batch_seed": seed,
            "scenario": label,
            "faults": [str(f) for f in faults],
            "faults_injected_on_purpose": True,
            "expected_outcome": expected_s,
            "arm": "MuJoCo SO-101 (physics)" if arm == "mujoco" else "fake",
            "ot2": "fake (instant)",
            "reader": "fake (instant)",
            "step_timeout_s": step_timeout_s,
        }
        orch = Orchestrator(fast_plan, drivers, runs_dir=runs_dir, abort_timeout_s=abort_timeout_s,
                            run_id=f"batch-{i:04d}", run_info=info)
        try:
            result = call_with_timeout(orch.run, orch.max_run_seconds() + 2.0)
            if result.state == RunState.DONE:
                outcome = "DONE"
            elif result.failure_category is not None:
                outcome = result.failure_category.value
            else:
                outcome = "FAILED_WITHOUT_CATEGORY"
            log_path = result.log_path
        except CallTimeout:
            outcome, log_path = "HUNG", None
        results.append(BatchRun(i, label, faults, expected_s, outcome, log_path))
        if echo_progress:
            mark = "" if outcome == expected_s else f"   <-- expected {expected_s}"
            print(f"  run {i + 1:>3}/{runs}  {label:<38} {outcome}{mark}")
    return results


def cmd_batch(args) -> int:
    from .plan import load_plan

    plan = load_plan(args.plan)
    runs_dir = Path(args.runs_dir or f"runs/batch-{datetime.now():%Y%m%d-%H%M%S}")
    arm_note = "MuJoCo SO-101 arm (physics)" if args.arm == "mujoco" else "fake arm"
    print(f"Batch: {args.runs} simulated runs of '{plan.name}', seed {args.seed}, {arm_note}, "
          "instant stand-in OT-2 and reader.")
    print("Faults are injected on purpose from a fixed menu we chose:")
    counts = Counter(label for label, _ in schedule(args.runs, args.seed))
    for label, texts in dict.fromkeys(DEFAULT_MENU):
        faults = ", ".join(texts) if texts else "-"
        print(f"  {counts[label]:>3} x  {label:<38} {faults}")
    print()
    t0 = time.monotonic()
    results = run_batch(plan, runs=args.runs, seed=args.seed, arm=args.arm, runs_dir=runs_dir,
                        echo_progress=True)
    wrong = [r for r in results if r.outcome != r.expected]
    print(f"\n{len(results)} runs in {time.monotonic() - t0:.1f} s of computer time. Logs: {runs_dir}")
    if wrong:
        print(f"{len(wrong)} run(s) did not end as the safety rules predict; look at those logs.")
        return 1
    print("Every run ended as the safety rules predict.")
    print(f"Next: python -m benchpilot.report {runs_dir}")
    return 0
