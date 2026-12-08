"""Command line entry point.

    python -m benchpilot run   plans/water_run.yaml [--arm mujoco|fake] [--view] [--ot2 sim|fake]
                               [--fault STEP:KIND ...] [--protocol FILE]
                               [--setup auto|standard|centrifuge]
    python -m benchpilot chaos plans/water_run.yaml [--runs 300 --seed 0] [--arm fake|mujoco]
    python -m benchpilot batch plans/water_run.yaml [--runs 45 --seed 0] [--arm mujoco|fake]
    python -m benchpilot report [FOLDER] [--chart FILE.png]   (same as python -m benchpilot.report)
    python -m benchpilot serve [--port 8000]                  REST API + dashboard on http://127.0.0.1:8000
    python -m benchpilot export [FOLDER] [--watch 10]         run logs -> PostgreSQL, for the Grafana dashboard

Every number printed is a simulation number.

Exit codes for `run`: 0 = DONE and QC passed (or no QC), 1 = FAILED,
2 = bad input, 3 = DONE but the plate failed its volume check.
"""

from __future__ import annotations

import argparse
import sys
import time
from datetime import datetime
from pathlib import Path

from .batch import cmd_batch
from .chaos import run_chaos
from .drivers import make_drivers, setup_for
from .faults import FaultKind, check_faults_for_run, parse_fault
from .orchestrator import Orchestrator, RunState
from .plan import load_plan
from .report import add_arguments as add_report_arguments
from .report import run_report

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
    check_faults_for_run(plan, faults, ot2=args.ot2)  # (use --ot2 fake to inject an OT-2 fault)
    # Paths inside a plan (like the protocol file) are relative to the project folder,
    # i.e. the folder that holds plans/. A --protocol path is relative to where you are.
    base_dir = Path.cwd() if args.protocol else plan_path.parent.parent
    if args.view and args.arm != "mujoco":
        raise ValueError("--view needs the MuJoCo arm (--arm mujoco)")
    setup = setup_for(plan.machines, args.setup) if args.arm == "mujoco" else "standard"
    if args.arm != "mujoco" and args.setup == "centrifuge":
        raise ValueError("--setup centrifuge needs the MuJoCo arm (--arm mujoco); the fake arm has no bench")
    drivers = make_drivers(ot2=args.ot2, arm=args.arm, base_dir=base_dir, time_scale=1.0 / args.speed,
                           faults=faults, arm_speed=args.speed if args.view else None,
                           ot2_python=args.ot2_python, setup=setup)
    run_info = {"simulated": True, "faults": [str(f) for f in faults], "arm": args.arm, "ot2": args.ot2,
                "setup": setup}
    orch = Orchestrator(plan, drivers, runs_dir=args.runs_dir, echo=not args.quiet, run_info=run_info)

    print(f"BenchPilot: running plan '{plan.name}' ({len(plan.steps)} steps), run_id={orch.run_id}")
    arm_name = "MuJoCo SO-101 (physics)" if args.arm == "mujoco" else "fake"
    machines = f"arm={arm_name}, ot2={'Opentrons simulator' if args.ot2 == 'sim' else 'fake'}, reader={'mock, tray in the physics' if args.arm == 'mujoco' else 'mock'}"
    if "centrifuge" in plan.machines:
        machines += ", centrifuge=" + ("MuJoCo rotor and lid (liquid not simulated)" if setup == "centrifuge" else "mock")
    print(f"Machines: {machines}")
    if args.arm == "mujoco":
        print(f"Bench:   {setup}" + (" (centrifuge added; the arm stands on a rail to reach it)" if setup == "centrifuge" else ""))
    print("Every number below is a simulation number.")
    if faults:
        print("Injected faults: " + ", ".join(str(f) for f in faults))
    print()
    if not args.view:
        return _report(orch.run(), drivers)

    import mujoco.viewer

    arm = drivers["arm"]
    bench = arm.build()
    with mujoco.viewer.launch_passive(bench.m, bench.d) as viewer:
        arm.viewer = viewer
        code = _report(orch.run(), drivers)
        print("\nClose the viewer window to exit.")
        while viewer.is_running():
            time.sleep(0.1)
    return code


def _report(result, drivers) -> int:
    print()
    if result.state == RunState.DONE:
        print(f"RESULT: DONE in {result.duration_s:.2f} s of computer time")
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
    arm = drivers["arm"]
    bench = getattr(arm, "bench", None)
    if bench is not None:  # the MuJoCo arm: what the physics says (simulation numbers)
        for mv in arm.moves:
            p = mv["placement"]
            frame = "Opentrons deck x/y" if p["nest"] == "ot2_slot_1" else "bench x/y"
            print(f"ARM:    {mv['plate_from']:>11} -> {mv['plate_at']:<11} off by {p['dist_mm']:.2f} mm "
                  f"({frame}: {p['dx_mm']:+.2f}, {p['dy_mm']:+.2f} mm), {mv['sim_seconds']:.1f} s simulated")
        rep = bench.report
        print(f"ZONE:   arm inside the OT-2's space for {rep.zone_steps_inside * bench.dt:.1f} s simulated, "
              f"{rep.zone_violations} physics steps of that without the zone lock")
        print(f"PLATE:  {arm.world.plate_location} (orchestrator), {bench.plate_location()} (MuJoCo physics)")
        for sp in getattr(drivers.get("centrifuge"), "spins", []):
            print(f"SPIN:   asked {sp['rpm']:g} rpm for {sp['duration_s']:g} s, reached {sp['rpm_reached']:g} rpm "
                  f"(lowest at speed {sp['rpm_min_at_speed']:g}), {sp['rcf_g']:g} x g at {sp['rotor_radius_mm']:g} mm, "
                  f"{sp['sim_seconds']:.1f} s simulated, rotor indexed back to {sp['index_error_deg']:+.2f} deg")
    else:
        print(f"PLATE:  {arm.world.plate_location}")
    print(f"LOG:    {result.log_path}")
    if result.state != RunState.DONE:
        return 1
    return 3 if result.qc_passed is False else 0


def cmd_chaos(args: argparse.Namespace) -> int:
    plan = load_plan(args.plan)
    runs_dir = args.runs_dir or f"runs/chaos-{datetime.now():%Y%m%d-%H%M%S}"
    print(f"Chaos test: {args.runs} runs of '{plan.name}', fault rate {args.rate}, seeds {args.seed}..{args.seed + args.runs - 1}")
    if args.step_timeout is None:
        args.step_timeout = 3.0 if args.arm == "mujoco" else 0.25
    arm_note = "MuJoCo arm" if args.arm == "mujoco" else "fake arm"
    print(f"(compressed time: {arm_note}, instant fake OT-2 and reader, {args.step_timeout}s step timeouts)\n")
    report = run_chaos(plan, runs=args.runs, seed=args.seed, rate=args.rate,
                       step_timeout_s=args.step_timeout, runs_dir=runs_dir, arm=args.arm)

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

    run = sub.add_parser("run", help="run a plan once (MuJoCo arm, Opentrons simulator, mock reader)")
    run.add_argument("plan", help="path to a plan YAML file, e.g. plans/water_run.yaml")
    run.add_argument("--runs-dir", default="runs", help="where to write the .jsonl log (default: runs)")
    run.add_argument("--speed", type=float, default=1.0,
                     help="speed multiplier for the fake machines, and for the MuJoCo arm in the viewer "
                          "(e.g. 5 = five times faster). Without --view the MuJoCo arm always runs flat out")
    run.add_argument("--fault", action="append", default=[], metavar="TARGET:KIND[:TIMES]", help=FAULT_HELP)
    run.add_argument("--ot2", choices=["sim", "fake"], default="sim",
                     help="sim = Opentrons' own simulator runs the protocol (default); fake = instant stand-in")
    run.add_argument("--protocol", metavar="PATH", help="use this OT-2 protocol file instead of the plan's")
    run.add_argument("--ot2-python", metavar="PYTHON", default=None,
                     help="the Python that runs Opentrons' simulator (default: $BENCHPILOT_OT2_PYTHON, "
                          "else this Python). Needed on Python 3.12+, where Opentrons 8.8.2 does not run")
    run.add_argument("--arm", choices=["mujoco", "fake"], default="mujoco",
                     help="mujoco = the SO-101 in MuJoCo physics (default); fake = the 1-second stand-in")
    run.add_argument("--view", action="store_true",
                     help="watch the MuJoCo bench in a 3D window while the plan runs (real time x --speed)")
    run.add_argument("--setup", choices=["auto", "standard", "centrifuge"], default="auto",
                     help="the MuJoCo bench: standard = hotel, OT-2, reader; centrifuge = the same plus a "
                          "centrifuge in the physics (the arm stands on a rail to reach it). auto (default) = "
                          "centrifuge when the plan uses the centrifuge, else standard")
    run.add_argument("--quiet", action="store_true", help="only print the final result")
    run.set_defaults(func=cmd_run)

    chaos = sub.add_parser("chaos", help="run a plan many times with random faults and check the safety rules")
    chaos.add_argument("plan")
    chaos.add_argument("--runs", type=int, default=300)
    chaos.add_argument("--seed", type=int, default=0, help="first random seed; the same seed gives the same faults")
    chaos.add_argument("--rate", type=float, default=0.15, help="chance of a fault per step (default 0.15)")
    chaos.add_argument("--step-timeout", type=float, default=None,
                       help="compressed timeout for every step, seconds (default 0.25; 3 with --arm mujoco)")
    chaos.add_argument("--arm", choices=["fake", "mujoco"], default="fake",
                       help="fake = instant stand-in (default, fast); mujoco = the physics arm (slower)")
    chaos.add_argument("--runs-dir", default=None, help="default: runs/chaos-<time>")
    chaos.set_defaults(func=cmd_chaos)

    batch = sub.add_parser("batch", help="run a plan many times with a fixed, chosen mix of faults (for the report)")
    batch.add_argument("plan")
    batch.add_argument("--runs", type=int, default=45, help="how many runs (default 45: 3 rounds of the menu)")
    batch.add_argument("--seed", type=int, default=0, help="shuffles the order; the same seed gives the same batch")
    batch.add_argument("--arm", choices=["mujoco", "fake"], default="mujoco",
                       help="mujoco = the physics arm (default); fake = instant stand-in (much faster)")
    batch.add_argument("--runs-dir", default=None, help="default: runs/batch-<time>")
    batch.set_defaults(func=cmd_batch)

    report = sub.add_parser("report", help="summarise run logs: success rate, failures, step durations, chart")
    add_report_arguments(report)
    report.set_defaults(func=run_report)

    export = sub.add_parser("export", help="copy run logs into PostgreSQL for the Grafana dashboard")
    from .metrics import add_arguments as add_export_arguments
    from .metrics import run_export

    add_export_arguments(export)
    export.set_defaults(func=run_export)

    serve = sub.add_parser("serve", help="the REST API and dashboard on this computer (http://127.0.0.1:8000)")
    from .api.serve import add_arguments as add_serve_arguments
    from .api.serve import cmd_serve

    add_serve_arguments(serve)
    serve.set_defaults(func=cmd_serve)

    args = parser.parse_args(argv)
    try:
        return args.func(args)
    except ValueError as exc:  # bad plan or bad --fault: explain, don't dump a traceback
        print(f"error: {exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
