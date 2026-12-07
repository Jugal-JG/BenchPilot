"""Template for a new simulated machine (milestone 11). Copy this file to start one.

    cp benchpilot/drivers/template.py benchpilot/drivers/my_machine.py

Then, in the copy:

  1. Rename TemplateMachine, and list its actions in ACTION_DURATIONS (how long each
     takes, in seconds, before the run's speed is applied).
  2. Put in RETRY_SAFE_ACTIONS only the actions that move no plate and can be repeated
     without changing anything (a lid, a reading). The orchestrator retries only these.
  3. Write what each action does in _perform(). Return Result(ok=False, error_code=...)
     when it can't; never raise, except ConnectionError when the machine is unreachable.
  4. If the plate can sit in this machine, give the place a name and register a guard
     (see PLACE and _guard below): the arm asks it before it reaches in.
  5. If a mistake in a plan's params can be caught before anything moves, check it in
     validate(): preflight calls it for every step of the plan.
  6. Add the machine to make_drivers() in drivers/__init__.py, and add a case for it to
     CASES in tests/test_driver_contract.py. Those tests check the rules every driver
     must follow (status never blocks, abort is quick and safe twice, a hang is freed
     by abort, an unknown action is refused, ...). Then add its own tests.

What FakeDriver (the base) already does for you, so a new machine gets it for free:
the DISCONNECTED/IDLE/BUSY/ERROR/ABORTED states, connect(), a status() that never
blocks, abort() that wakes any wait at once, refusing unknown actions, and the
injected faults (hang, error, transient, disconnect, connect_fail, status_glitch,
abort_hang) that the chaos tests and the dashboard use.

TemplateMachine itself is a working example (a plate sealer that heat-seals a foil
onto the plate), so the contract tests run on it and keep this file honest.
Every number it reports is a simulation number.
"""

from __future__ import annotations

from ..faults import FaultInjector, FaultKind
from . import world as W
from .base import Command, Result
from .fake import FakeDriver

#: The plate's place inside this machine, as plans name it (move_plate source/destination).
PLACE = "sealer"


class TemplateMachine(FakeDriver):
    """A simulated plate sealer: open the door, the arm puts the plate in, seal, open."""

    # 1. actions and how long each takes (seconds, before the run's speed)
    ACTION_DURATIONS = {"open_door": 0.3, "close_door": 0.3, "seal": 1.5}
    # 2. safe to repeat: they move no plate and change nothing if done twice
    RETRY_SAFE_ACTIONS = frozenset({"open_door", "close_door"})

    def __init__(self, name: str, *, time_scale: float = 1.0, faults: FaultInjector | None = None,
                 world: W.FakeWorld | None = None) -> None:
        super().__init__(name, time_scale=time_scale, faults=faults, world=world)
        self.door_open = False
        # 4. the arm asks this before reaching into the sealer
        self.world.place_guards[PLACE] = self._guard

    def _guard(self) -> str | None:
        return None if self.door_open else "the sealer door is closed"

    # 5. catch bad params before anything moves
    def validate(self, cmd: Command) -> Result:
        if cmd.action == "seal":
            temp = cmd.params.get("temperature_c", 165)
            if not isinstance(temp, (int, float)) or not 100 <= temp <= 190:
                return Result(ok=False, message=f"seal temperature {temp} C is outside 100-190 C",
                              error_code="BAD_PARAMS")
        return Result(ok=True)

    # 3. what each action does
    def _perform(self, cmd: Command, duration: float, fault: FaultKind | None) -> Result:
        if cmd.action == "seal":
            if self.door_open:
                return Result(ok=False, message="the door is open", error_code="DOOR_OPEN")
            if self.world.plate_location != PLACE:
                return Result(ok=False, message="no plate in the sealer", error_code="NO_PLATE")
        result = super()._perform(cmd, duration, fault)  # waits `duration`, wakes at once on abort
        if not result.ok:
            return result
        if cmd.action in ("open_door", "close_door"):
            self.door_open = cmd.action == "open_door"
        if cmd.action == "seal":
            result.data = {"temperature_c": cmd.params.get("temperature_c", 165), "sealed": True}
        return result
