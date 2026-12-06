"""The driver contract: the one interface every machine must speak.

The orchestrator never talks to a robot arm, a liquid handler or a plate
reader directly. It only talks to a `Driver`. Today the drivers are fakes;
later the same contract will be implemented by a MuJoCo arm, the Opentrons
simulator and a mock reader, and the orchestrator will not need to change.
"""

from __future__ import annotations

from abc import ABC, abstractmethod
from enum import Enum
from typing import Any

from pydantic import BaseModel, Field


class Command(BaseModel):
    """One instruction sent to one machine, e.g. "move_plate from hotel to ot2_slot_1"."""

    step_id: str
    action: str
    params: dict[str, Any] = Field(default_factory=dict)


class Result(BaseModel):
    """What a machine reports back after a command. `ok=False` means it failed."""

    ok: bool
    message: str = ""
    data: dict[str, Any] = Field(default_factory=dict)
    #: Short machine-readable reason for a failure, e.g. "PLATE_DROPPED".
    error_code: str | None = None
    #: The machine's hint that trying again might work. The orchestrator
    #: still decides: it only retries retry-safe actions.
    retryable: bool = False


class DriverState(str, Enum):
    DISCONNECTED = "DISCONNECTED"  # not connected, or the connection was lost
    IDLE = "IDLE"  # ready for a command
    BUSY = "BUSY"  # executing a command
    ERROR = "ERROR"  # a command failed; needs attention
    ABORTED = "ABORTED"  # abort() was called; motion stopped


class DriverStatus(BaseModel):
    name: str
    state: DriverState
    detail: str = ""
    #: True while the machine has a plate in its gripper. A machine holding
    #: a plate is never retried: repeating a half-done move could crash or drop it.
    holding_plate: bool = False

    @property
    def ready(self) -> bool:
        return self.state == DriverState.IDLE


class Driver(ABC):
    """Base class for every machine driver.

    Rules every driver must follow:
      * connect()  - get the machine ready; raise an exception if it cannot.
      * status()   - return quickly, never block, never raise.
      * execute()  - run one command and return a Result. Raise ConnectionError
                     if the machine cannot be reached. It should try to finish
                     within `timeout_s`, but the orchestrator does not trust
                     that: it enforces the timeout itself.
      * abort()    - stop whatever the machine is doing, as fast as possible.
                     Must be safe to call at any time, even twice, even when idle.
    """

    #: Short name the plan uses to address this machine, e.g. "arm".
    name: str
    #: The actions this machine understands, e.g. {"move_plate", "home"}.
    supported_actions: frozenset[str] = frozenset()
    #: Actions that are safe to simply run again after a "try again" failure:
    #: they move no plate and repeating them changes nothing (e.g. a reading).
    retry_safe_actions: frozenset[str] = frozenset()

    @abstractmethod
    def connect(self) -> None: ...

    @abstractmethod
    def status(self) -> DriverStatus: ...

    @abstractmethod
    def execute(self, cmd: Command, timeout_s: float) -> Result: ...

    @abstractmethod
    def abort(self) -> None: ...

    def validate(self, cmd: Command) -> Result:
        """Optional dry-run check, called during preflight before anything moves.

        Not one of the four core calls: the default says "fine". A driver
        overrides it when it can catch a problem early, e.g. the OT-2 driver
        simulates the protocol so a misspelled labware name fails preflight
        instead of failing halfway through a run.
        """
        return Result(ok=True)
