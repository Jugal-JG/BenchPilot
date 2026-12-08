"""Chaos testing: run a plan many times with random faults and check the safety rules.

Time is compressed so hundreds of runs take seconds: fake actions are
instant and every step's timeout is shortened (e.g. 0.25 s instead of 10 s).
With arm="mujoco" the arm is the MuJoCo physics arm (each run builds a fresh
bench, about half a second), so the same safety rules are checked against physics.
"""

from __future__ import annotations

import random
import time
from collections import Counter
from dataclasses import dataclass, field
from pathlib import Path

from .drivers import make_fake_drivers
from .drivers.world import HOTEL
from .faults import Fault, FaultInjector, predict_outcome, random_faults
from .orchestrator import CallTimeout, Orchestrator, RunState, call_with_timeout
from .plan import Plan


@dataclass
class ChaosRun:
    seed: int
    faults: list[Fault]
    predicted: str  # "DONE" or a failure category
    outcome: str  # "DONE", a failure category, "FAILED_WITHOUT_CATEGORY" or "HUNG"
    duration_s: float
    max_duration_s: float
    plate_location: str
    unsafe_repeats: list[str]  # steps that ran more than once although not retry-safe
    log_path: Path | None

    @property
    def problems(self) -> list[str]:
        p = []
        if self.outcome == "HUNG":
            p.append(f"did not finish within {self.max_duration_s:.1f}s")
        elif self.outcome == "FAILED_WITHOUT_CATEGORY":
            p.append("FAILED with no failure category")
        elif self.outcome != self.predicted:
            p.append(f"expected {self.predicted}, got {self.outcome}")
        if self.unsafe_repeats:
            p.append(f"non-retry-safe step(s) executed twice: {self.unsafe_repeats}")
        if self.outcome == "DONE" and self.plate_location != HOTEL:
            p.append(f"DONE but plate is at {self.plate_location}, not back in the hotel")
        return p


@dataclass
class ChaosReport:
    runs: list[ChaosRun] = field(default_factory=list)

    @property
    def outcomes(self) -> Counter[str]:
        return Counter(r.outcome for r in self.runs)

    @property
    def bad_runs(self) -> list[ChaosRun]:
        return [r for r in self.runs if r.problems]


def run_chaos(
    plan: Plan,
    *,
    runs: int = 300,
    seed: int = 0,
    rate: float = 0.15,
    step_timeout_s: float = 0.25,
    abort_timeout_s: float = 0.25,
    runs_dir: str | Path = "runs/chaos",
    arm: str = "fake",
) -> ChaosReport:
    fast_plan = plan.with_timing(timeout_s=step_timeout_s, retry_delay_s=0.0)
    report = ChaosReport()
    for i in range(runs):
        run_seed = seed + i
        faults = random_faults(fast_plan, random.Random(run_seed), rate)
        injector = FaultInjector(faults)
        drivers = make_fake_drivers(time_scale=0.0, faults=injector)
        if arm == "mujoco":
            from .drivers.mujoco_arm import MujocoArm

            drivers["arm"] = MujocoArm("arm", world=drivers["ot2"].world, faults=injector)
            drivers["arm"].build()  # build the physics before the run's clock starts
        elif arm != "fake":
            raise ValueError(f"unknown arm '{arm}' (choose fake or mujoco)")
        predicted = predict_outcome(fast_plan, faults, {n: d.retry_safe_actions for n, d in drivers.items()})
        expected = predicted.value if predicted else "DONE"
        orch = Orchestrator(fast_plan, drivers, runs_dir=runs_dir, abort_timeout_s=abort_timeout_s,
                            run_id=f"chaos-{run_seed:05d}",
                            run_info={"simulated": True, "seed": run_seed, "faults": [str(f) for f in faults],
                                      "faults_injected_on_purpose": True, "expected_outcome": expected,
                                      "arm": arm})
        limit = orch.max_run_seconds() + 2.0  # +2 s for thread start-up on a busy machine

        t0 = time.monotonic()
        try:
            result = call_with_timeout(orch.run, limit)
            if result.state == RunState.DONE:
                outcome = "DONE"
            elif result.state == RunState.FAILED and result.failure_category is not None:
                outcome = result.failure_category.value
            else:
                outcome = "FAILED_WITHOUT_CATEGORY"
            log_path = result.log_path
        except CallTimeout:
            outcome, log_path = "HUNG", None

        actions = {s.id: s.action for s in fast_plan.steps}
        unsafe = sorted(
            step_id
            for d in drivers.values()
            for step_id, n in getattr(d, "executions", {}).items()
            if n > 1 and actions[step_id] not in d.retry_safe_actions
        )
        report.runs.append(ChaosRun(
            seed=run_seed,
            faults=faults,
            predicted=expected,
            outcome=outcome,
            duration_s=time.monotonic() - t0,
            max_duration_s=limit,
            plate_location=drivers["arm"].world.plate_location,
            unsafe_repeats=unsafe,
            log_path=log_path,
        ))
    return report
