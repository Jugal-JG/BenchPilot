"""Failure categories and fault injection.

To prove the orchestrator stops safely, we make the fake machines misbehave
on purpose. A `Fault` says what goes wrong and where:

    reader_read:transient     the read fails once with a "try again" error
    reader_read:transient:3   ...three times in a row
    arm_ot2_to_reader:drop_plate   the arm drops the plate mid-move
    ot2:connect_fail          the OT-2 cannot connect during preflight

Step faults target a step id; machine faults target a machine name.
"""

from __future__ import annotations

import random
import threading
from dataclasses import dataclass
from enum import Enum
from typing import Iterable, Mapping

from .plan import Plan


class FailureCategory(str, Enum):
    PREFLIGHT_FAILED = "PREFLIGHT_FAILED"  # a machine missing, not ready, or misconfigured before anything moved
    TIMEOUT = "TIMEOUT"  # a step took longer than its timeout_s
    PLATE_DROPPED = "PLATE_DROPPED"  # the arm lost the plate
    DISCONNECTED = "DISCONNECTED"  # lost contact with a machine mid-run
    DRIVER_ERROR = "DRIVER_ERROR"  # a machine reported ok=False (and it was not safe or not possible to retry)
    DRIVER_EXCEPTION = "DRIVER_EXCEPTION"  # driver code crashed (a bug)
    OPERATOR_ABORT = "OPERATOR_ABORT"  # a person stopped the run (Ctrl+C, or the API's abort)


class FaultKind(str, Enum):
    # step faults: happen while a machine executes one step
    HANG = "hang"  # machine stops answering until aborted
    ERROR = "error"  # machine reports a non-retryable failure
    TRANSIENT = "transient"  # machine reports a "try again" failure
    DROP_PLATE = "drop_plate"  # arm drops the plate (move_plate steps only)
    DISCONNECT = "disconnect"  # connection lost mid-step
    # machine faults: happen outside a step
    CONNECT_FAIL = "connect_fail"  # connect() fails in preflight
    STATUS_GLITCH = "status_glitch"  # status() says BUSY a few times before IDLE
    ABORT_HANG = "abort_hang"  # abort() itself never returns


STEP_FAULTS = (FaultKind.HANG, FaultKind.ERROR, FaultKind.TRANSIENT, FaultKind.DROP_PLATE, FaultKind.DISCONNECT)
MACHINE_FAULTS = (FaultKind.CONNECT_FAIL, FaultKind.STATUS_GLITCH, FaultKind.ABORT_HANG)


@dataclass(frozen=True)
class Fault:
    target: str  # step id (step faults) or machine name (machine faults)
    kind: FaultKind
    times: int = 1  # how many times it happens before the machine behaves again

    def __str__(self) -> str:
        return f"{self.target}:{self.kind.value}" + (f":{self.times}" if self.times != 1 else "")


def parse_fault(text: str) -> Fault:
    """'reader_read:transient:2' -> Fault('reader_read', TRANSIENT, 2)"""
    parts = text.split(":")
    if len(parts) not in (2, 3):
        raise ValueError(f"bad fault '{text}': use TARGET:KIND or TARGET:KIND:TIMES")
    try:
        kind = FaultKind(parts[1])
    except ValueError:
        raise ValueError(f"unknown fault kind '{parts[1]}'; choose from {[k.value for k in FaultKind]}") from None
    times = int(parts[2]) if len(parts) == 3 else 1
    if times < 1:
        raise ValueError("TIMES must be 1 or more")
    return Fault(parts[0], kind, times)


def validate_faults(plan: Plan, faults: Iterable[Fault]) -> None:
    steps = {s.id: s for s in plan.steps[1:]}
    for f in faults:
        if f.kind in STEP_FAULTS:
            if f.target not in steps:
                raise ValueError(f"fault {f}: '{f.target}' is not a step id (preflight cannot take step faults)")
            if f.kind == FaultKind.DROP_PLATE and steps[f.target].action != "move_plate":
                raise ValueError(f"fault {f}: drop_plate only applies to move_plate steps")
        elif f.target not in plan.machines:
            raise ValueError(f"fault {f}: '{f.target}' is not a machine in this plan")


def check_faults_for_run(plan: Plan, faults: Iterable[Fault], *, ot2: str) -> None:
    """validate_faults, plus: Opentrons' real simulator can't take injected faults."""
    faults = list(faults)
    validate_faults(plan, faults)
    ot2_targets = {"ot2"} | {s.id for s in plan.steps if s.machine == "ot2"}
    if ot2 == "sim" and any(f.target in ot2_targets for f in faults):
        raise ValueError("faults can't be injected into Opentrons' real simulator; "
                         "use the stand-in OT-2 (ot2: fake) for this fault")


class FaultInjector:
    """Holds the faults for one run. Drivers ask it 'should I misbehave now?'.

    Each fault is used up after `times` uses. Thread-safe, because drivers
    are called from helper threads.
    """

    def __init__(self, faults: Iterable[Fault] = ()) -> None:
        self.faults = list(faults)
        self._left: dict[tuple[str, FaultKind], int] = {}
        for f in self.faults:
            self._left[(f.target, f.kind)] = self._left.get((f.target, f.kind), 0) + f.times
        self._lock = threading.Lock()

    def take(self, target: str, kind: FaultKind) -> bool:
        with self._lock:
            n = self._left.get((target, kind), 0)
            if n <= 0:
                return False
            self._left[(target, kind)] = n - 1
            return True

    def take_step(self, step_id: str) -> FaultKind | None:
        for kind in STEP_FAULTS:
            if self.take(step_id, kind):
                return kind
        return None


def random_faults(plan: Plan, rng: random.Random, rate: float = 0.15) -> list[Fault]:
    """Pick random faults: each step has `rate` chance of one step fault,
    each machine has a smaller chance of each machine fault."""
    faults: list[Fault] = []
    for step in plan.steps[1:]:
        if rng.random() < rate:
            kinds = [FaultKind.HANG, FaultKind.ERROR, FaultKind.TRANSIENT, FaultKind.DISCONNECT]
            if step.action == "move_plate":
                kinds.append(FaultKind.DROP_PLATE)
            kind = rng.choice(kinds)
            times = rng.choice([1, 1, 2, 3]) if kind == FaultKind.TRANSIENT else 1
            faults.append(Fault(step.id, kind, times))
    for machine in sorted(plan.machines):
        for kind in MACHINE_FAULTS:
            if rng.random() < rate / 3:
                times = rng.choice([1, 2, 3]) if kind == FaultKind.STATUS_GLITCH else 1
                faults.append(Fault(machine, kind, times))
    return faults


def predict_outcome(
    plan: Plan, faults: Iterable[Fault], retry_safe: Mapping[str, Iterable[str]]
) -> FailureCategory | None:
    """What *should* happen with these faults? None means the run should reach DONE.

    This is an independent statement of the safety rules, used to check the
    orchestrator: the first fault the run hits decides the outcome, and a
    "try again" failure is only survived on a retry-safe action with enough retries.
    """
    left = {(f.target, f.kind): f.times for f in faults}
    preflight = plan.steps[0]
    for m in plan.machines:
        if left.get((m, FaultKind.CONNECT_FAIL)):
            return FailureCategory.PREFLIGHT_FAILED
        if left.get((m, FaultKind.STATUS_GLITCH), 0) > preflight.retries:
            return FailureCategory.PREFLIGHT_FAILED
    for step in plan.steps[1:]:
        for kind in STEP_FAULTS:  # same order the injector uses
            if not left.get((step.id, kind)):
                continue
            if kind == FaultKind.TRANSIENT:
                safe = step.action in set(retry_safe.get(step.machine, ()))
                if safe and left[(step.id, kind)] <= step.retries:
                    continue  # retries absorb it
                return FailureCategory.DRIVER_ERROR
            return {
                FaultKind.HANG: FailureCategory.TIMEOUT,
                FaultKind.ERROR: FailureCategory.DRIVER_ERROR,
                FaultKind.DROP_PLATE: FailureCategory.PLATE_DROPPED,
                FaultKind.DISCONNECT: FailureCategory.DISCONNECTED,
            }[kind]
    return None
