"""A mock plate centrifuge (milestone 11), built from drivers/template.py.

What it simulates: a benchtop centrifuge with a swing-out plate rotor. The arm puts
the plate in through the lid; a short spin pulls the liquid down and pops bubbles
before the plate is read (bubbles scatter light and spoil an absorbance reading).

    open_lid     the lid opens (only once the rotor has stopped)
    close_lid    the lid closes and locks
    spin         params: rpm (100-4000), duration_s (at full speed, up to 3600),
                 counterbalance: true (a balance plate sits opposite this one)

Rules it keeps, like a real one:
  * it spins only with the lid closed, a plate in the rotor and a balance plate opposite
    (an unbalanced rotor shakes itself apart); bad params fail preflight, before anything moves
  * the arm can't reach in while the lid is closed or the rotor turns (a place guard)
  * abort cuts the motor, but the rotor coasts to a stop and the lid stays locked
    until it has; open_lid during the coast says "try again" (retry-safe)

No physics: the spin takes a fixed, short real time. Its data reports the spin's
simulated length (ramp up + time at speed + ramp down) and the g-force, from
RCF = 1.118e-5 x radius_cm x rpm^2 with an assumed rotor radius of 150 mm.
Every number it reports is a simulation number.
"""

from __future__ import annotations

import threading
import time

from ..faults import FaultInjector, FaultKind
from . import world as W
from .base import Command, Result
from .fake import FakeDriver

#: The plate's place in the centrifuge, as plans name it (move_plate source/destination).
PLACE = "centrifuge"

MIN_RPM, MAX_RPM = 100, 4000
MAX_SPIN_S = 3600
ROTOR_RADIUS_MM = 150.0  # assumed (a typical swing-out plate rotor); sets the g-force only
RAMP_RPM_PER_S = 200.0  # simulated acceleration and braking
COAST_S = 0.5  # real seconds (before the run's speed) the rotor takes to stop after an abort
SPIN_PARAMS = {"rpm", "duration_s", "counterbalance"}


def rcf_g(rpm: float, radius_mm: float = ROTOR_RADIUS_MM) -> float:
    """Relative centrifugal force (times gravity) at the plate."""
    return 1.118e-5 * (radius_mm / 10) * rpm**2


class MockCentrifuge(FakeDriver):
    ACTION_DURATIONS = {"open_lid": 0.3, "close_lid": 0.3, "spin": 2.0}
    RETRY_SAFE_ACTIONS = frozenset({"open_lid", "close_lid"})  # a lid moves no plate; twice changes nothing
    HANGS_INSIDE_ACTION = True  # a hang freezes it mid-spin: the worst case (lid locked, rotor turning)

    def __init__(self, name: str = "centrifuge", *, time_scale: float = 1.0, faults: FaultInjector | None = None,
                 world: W.FakeWorld | None = None) -> None:
        super().__init__(name, time_scale=time_scale, faults=faults, world=world)
        self.lid_open = False
        self.rpm = 0.0
        self._stops_at = 0.0  # time.monotonic() when a coasting rotor stands still
        self._rotor = threading.Lock()
        self.world.place_guards[PLACE] = self._guard

    # --- the rotor -------------------------------------------------------------------

    def rotor_turning(self) -> bool:
        with self._rotor:
            if self.rpm and self._stops_at and time.monotonic() >= self._stops_at:
                self.rpm, self._stops_at = 0.0, 0.0
            return self.rpm > 0

    def _guard(self) -> str | None:
        if self.rotor_turning():
            return "the centrifuge rotor is still turning"
        if not self.lid_open:
            return "the centrifuge lid is closed"
        return None

    def _coast(self) -> None:
        """The motor is cut; the rotor slows down by itself."""
        with self._rotor:
            if self.rpm:
                self._stops_at = time.monotonic() + COAST_S * self.time_scale

    # --- preflight ---------------------------------------------------------------------

    def validate(self, cmd: Command) -> Result:
        if cmd.action != "spin":
            return Result(ok=True)
        p = cmd.params
        problem = None
        unknown = sorted(set(p) - SPIN_PARAMS)
        rpm, secs = p.get("rpm"), p.get("duration_s")
        if unknown:
            problem = f"unknown spin param(s) {', '.join(unknown)} (known: {', '.join(sorted(SPIN_PARAMS))})"
        elif not isinstance(rpm, (int, float)) or isinstance(rpm, bool) or not MIN_RPM <= rpm <= MAX_RPM:
            problem = f"rpm {rpm!r} is outside {MIN_RPM}-{MAX_RPM}"
        elif not isinstance(secs, (int, float)) or isinstance(secs, bool) or not 0 < secs <= MAX_SPIN_S:
            problem = f"duration_s {secs!r} must be more than 0 and at most {MAX_SPIN_S}"
        elif p.get("counterbalance") is not True:
            problem = "counterbalance must be true: the rotor needs a balance plate opposite this one"
        if problem:
            return Result(ok=False, message=f"spin: {problem}", error_code="BAD_PARAMS")
        return Result(ok=True)

    # --- actions -----------------------------------------------------------------------

    def _perform(self, cmd: Command, duration: float, fault: FaultKind | None) -> Result:
        if cmd.action == "spin":
            return self._spin(cmd, duration, fault)
        if fault == FaultKind.HANG:
            self._abort.wait()
            return self._aborted()
        if cmd.action == "open_lid" and self.rotor_turning():
            return Result(ok=False, message="the lid stays locked until the rotor stops; try again",
                          error_code="LID_LOCKED", retryable=True)
        result = super()._perform(cmd, duration, fault)
        if result.ok:
            self.lid_open = cmd.action == "open_lid"
        return result

    def _spin(self, cmd: Command, duration: float, fault: FaultKind | None) -> Result:
        checked = self.validate(cmd)
        if not checked.ok:
            return checked
        if self.lid_open:
            return Result(ok=False, message="won't spin with the lid open", error_code="LID_OPEN")
        if self.world.plate_location != PLACE:
            return Result(ok=False, message=f"no plate in the rotor (plate is at {self.world.plate_location})",
                          error_code="NO_PLATE")
        rpm, secs = float(cmd.params["rpm"]), float(cmd.params["duration_s"])
        with self._rotor:
            self.rpm, self._stops_at = rpm, 0.0
        if fault == FaultKind.HANG:
            self._abort.wait()  # the controller stops answering mid-spin; only abort() cuts the motor
            self._coast()
            return self._aborted()
        if self._wait(duration):
            self._coast()
            return Result(ok=False, message="aborted mid-spin: the rotor is coasting to a stop, lid locked",
                          error_code="ABORTED")
        with self._rotor:
            self.rpm, self._stops_at = 0.0, 0.0
        ramp = rpm / RAMP_RPM_PER_S
        return Result(ok=True, message=f"spun {secs:g} s at {rpm:g} rpm (simulated)", data={
            "rpm": rpm, "duration_s": secs, "rcf_g": round(rcf_g(rpm), 1), "rotor_radius_mm": ROTOR_RADIUS_MM,
            "sim_seconds": round(2 * ramp + secs, 2), "simulated": True})
