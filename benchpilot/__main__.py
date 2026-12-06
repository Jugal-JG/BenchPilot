"""Command line entry point.

    python -m benchpilot run   plans/water_run.yaml [--fault STEP:KIND ...] [--protocol FILE] [--ot2 sim|fake]
    python -m benchpilot chaos plans/water_run.yaml [--runs 300 --seed 0]

Exit codes for `run`: 0 = DONE and QC passed (or no QC), 1 = FAILED,
2 = bad input, 3 = DONE but the plate failed its volume check.
"""

from __future__ import annotations

import argparse
import sys
from datetime import datetime
from pathlib import Path

from .chaos import run_chaos
from .drivers import make_drivers
from .faults import FaultKind, parse_fault, validate_faults
from .orchestrator import Orchestrator, RunState
from .plan import load_plan

FAULT_HELP = (
    "make something go wrong on purpose. TARGET is a step id or machine name. "
    "Step kinds: hang, error, transient, drop_plate, disconnect. "
    "Machine kinds: connect_fail, status_glitch, abort_hang. "
    "Optional TIMES repeats it, e.g. reader_read:transient:2"
)


def cmd_run(args: argparse.Namespace) -> int:
    plan_path = Path(args.plan).resolve()
    plan = load_plan(plan_path)
    if args.protocol:  # swap the protocol file in every run_protocol step
        plan = plan.model_copy(update={"steps": [
            s.model_copy(update={"params": {**s.params, "protocol": args.protocol}}) if s.action == "run_protocol" else s
            for s in plan.steps
        ]})
    faults = [parse_fault(f) for f in args.fault]
    validate_faults(plan, faults)
    ot2_targets = {"ot2"} | {s.id for s in plan.steps if s.machine == "ot2"}
    if args.ot2 == "sim" and any(f.target in ot2_targets for f in faults):
        raise ValueError("faults can't be injected into Opentrons' real simulator; "
                         "add --ot2 fake to use the stand-in OT-2 for this fault")
    # Paths inside a plan (like the protocol file) are relative to the project folder,
    # i.e. the folder that holds plans/. A --protocol path is relative to where you are.
    base_dir = Path.cwd() if args.protocol else plan_path.parent.parent
    drivers = make_drivers(ot2=args.ot2, base_dir=base_dir, time_scale=1.0 / args.speed, faults=faults)
    orch = Orchestrator(plan, drivers, runs_dir=args.runs_dir, echo=not args.quiet)

    print(f"BenchPilot: running plan '{plan.name}' ({len(plan.steps)} steps), run_id={orch.run_id}")
    print(f"Machines: arm=fake, ot2={'Opentrons simulator' if args.ot2 == 'sim' else 'fake'}, reader=mock")
    if faults:
        print("Injected faults: " + ", ".join(str(f) for f in faults))
    print()
    result = orch.run()

    print()
    if result.state == RunState.DONE:
        print(f"RESULT: DONE in {result.duration_s:.2f}s")
    else:
        print(f"RESULT: FAILED  category={result.failure_category.value}  step={result.failed_step}")
        print(f"        {result.message}")
    if result.qc_passed is not None:
        for step_id, r in result.step_results.items():
            qc = r.data.get("qc")
            if qc:
                verdict = "PASS" if qc["passed"] else "FAIL"
                print(f"QC:     {verdict}  ({step_id}) {qc['wells_checked']} wells, expected {qc['expected_volume_ul']:g} uL "
                      f"+/- {qc['tolerance_pct']:g}%, measured mean {qc['mean_ul']} uL "
                      f"(min {qc['min_ul']}, max {qc['max_ul']}, CV {qc['cv_pct']}%), "
                      f"{len(qc['wells_out_of_tolerance'])} wells out of tolerance")
    print(f"PLATE:  {drivers['arm'].world.plate_location}")
    print(f"LOG:    {result.log_path}")
    if result.state != RunState.DONE:
        return 1
    return 3 if result.qc_passed is False else 0


def cmd_chaos(args: argparse.Namespace) -> int:
    plan = load_plan(args.plan)
    runs_dir = args.runs_dir or f"runs/chaos-{datetime.now():%Y%m%d-%H%M%S}"
    print(f"Chaos test: {args.runs} runs of '{plan.name}', fault rate {args.rate}, seeds {args.seed}..{args.seed + args.runs - 1}")
    print(f"(compressed time: instant fake actions, {args.step_timeout}s step timeouts)\n")
    report = run_chaos(plan, runs=args.runs, seed=args.seed, rate=args.rate,
                       step_timeout_s=args.step_timeout, runs_dir=runs_dir)

    print(f"{'outcome':<20}{'runs':>6}")
    for outcome, n in sorted(report.outcomes.items(), key=lambda kv: (-kv[1], kv[0])):
        print(f"{outcome:<20}{n:>6}")
    longest = max(report.runs, key=lambda r: r.duration_s)
    print(f"\nlongest run: {longest.duration_s:.2f}s (seed {longest.seed}, limit {longest.max_duration_s:.1f}s)")
    retried = sum(1 for r in report.runs
                  if r.outcome == "DONE" and any(f.kind == FaultKind.TRANSIENT for f in r.faults))
    print(f"runs that reached DONE after surviving a 'try again' fault: {retried}")
    print(f"logs: {runs_dir}")

    bad = report.bad_runs
    if bad:
        print(f"\n{len(bad)} run(s) broke a rule:")
        for r in bad[:20]:
            print(f"  seed {r.seed}: {'; '.join(r.problems)}  faults=[{', '.join(map(str, r.faults))}]")
        return 1
    print("\nAll runs ended DONE or FAILED with a category, as predicted; none hung; no unsafe step was repeated.")
    return 0


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="benchpilot", description="Simulation-only lab workcell orchestrator")
    sub = parser.add_subparsers(dest="command", required=True)

    run = sub.add_parser("run", help="run a plan once with the fake machines")
    run.add_argument("plan", help="path to a plan YAML file, e.g. plans/water_run.yaml")
    run.add_argument("--runs-dir", default="runs", help="where to write the .jsonl log (default: runs)")
    run.add_argument("--speed", type=float, default=1.0, help="fake-machine speed multiplier, e.g. 10 = ten times faster")
    run.add_argument("--fault", action="append", default=[], metavar="TARGET:KIND[:TIMES]", help=FAULT_HELP)
    run.add_argument("--ot2", choices=["sim", "fake"], default="sim",
                     help="sim = Opentrons' own simulator runs the protocol (default); fake = instant stand-in")
    run.add_argument("--protocol", metavar="PATH", help="use this OT-2 protocol file instead of the plan's")
    run.add_argument("--quiet", action="store_true", help="only print the final result")
    run.set_defaults(func=cmd_run)

    chaos = sub.add_parser("chaos", help="run a plan many times with random faults and check the safety rules")
    chaos.add_argument("plan")
    chaos.add_argument("--runs", type=int, default=300)
    chaos.add_argument("--seed", type=int, default=0, help="first random seed; the same seed gives the same faults")
    chaos.add_argument("--rate", type=float, default=0.15, help="chance of a fault per step (default 0.15)")
    chaos.add_argument("--step-timeout", type=float, default=0.25, help="compressed timeout for every step, seconds")
    chaos.add_argument("--runs-dir", default=None, help="default: runs/chaos-<time>")
    chaos.set_defaults(func=cmd_chaos)

    args = parser.parse_args(argv)
    try:
        return args.func(args)
    except ValueError as exc:  # bad plan or bad --fault: explain, don't dump a traceback
        print(f"error: {exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
