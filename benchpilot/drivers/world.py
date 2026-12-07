"""A tiny shared 'world' for the machines.

Real machines share a physical bench: if the arm puts the plate on the
reader tray, the reader can then see it, and the liquid the OT-2 put in
the wells travels with the plate. The drivers share this object so they
can check the same things (is the plate where the step expects it? is the
tray open? how much liquid is in each well?) and so tests can look too.
"""

from __future__ import annotations

import math
import threading
from dataclasses import dataclass, field
from typing import Callable

# Named places a plate can be.
HOTEL = "hotel"
OT2_SLOT_1 = "ot2_slot_1"
READER_TRAY = "reader_tray"
GRIPPER = "gripper"  # in the arm's hand, mid-move
FLOOR = "floor"  # dropped
UNKNOWN = "unknown"  # the physics can't place it anywhere known (e.g. propped up on a machine)

#: The OT-2's working space (its deck and the air above it, inside its frame).
OT2_ZONE = "ot2_zone"

ROWS = "ABCDEFGH"
WELLS_96 = [f"{r}{c}" for c in range(1, 13) for r in ROWS]  # A1, B1, ... H12 (column by column)


@dataclass
class PlateState:
    """The plate and what is in it. Defaults: Corning 96-well flat-bottom plate,
    dimensions from its Opentrons labware definition."""

    load_name: str = "corning_96_wellplate_360ul_flat"
    well_shape: str = "circular"  # or "rectangular"
    well_diameter_mm: float | None = 6.86
    well_x_mm: float | None = None  # rectangular wells only
    well_y_mm: float | None = None
    well_max_ul: float = 360.0
    volumes_ul: dict[str, float] = field(default_factory=dict)  # well name -> liquid volume

    @property
    def well_area_mm2(self) -> float:
        """Floor area of one well. Liquid height = volume / area (for a straight-sided well)."""
        if self.well_shape == "circular" and self.well_diameter_mm:
            return math.pi * (self.well_diameter_mm / 2) ** 2
        return float(self.well_x_mm or 0) * float(self.well_y_mm or 0)


class ZoneLock:
    """Who may be inside the OT-2's working space right now: nobody, "arm" or "ot2".

    The OT-2 takes the zone for the whole time its protocol runs; the arm takes it
    before it reaches into the OT-2 and gives it back only once it is out again.
    Whoever asks second is refused (never made to wait), so a refused arm move
    fails straight away, before anything moves.
    """

    def __init__(self, name: str = OT2_ZONE) -> None:
        self.name = name
        self._holder: str | None = None
        self._lock = threading.Lock()

    @property
    def holder(self) -> str | None:
        return self._holder

    def acquire(self, owner: str) -> bool:
        """Take the zone. True if `owner` now holds it (also if it already did)."""
        with self._lock:
            if self._holder in (None, owner):
                self._holder = owner
                return True
            return False

    def release(self, owner: str) -> None:
        """Give the zone back. Does nothing if `owner` does not hold it."""
        with self._lock:
            if self._holder == owner:
                self._holder = None


@dataclass
class FakeWorld:
    plate_location: str = HOTEL
    reader_tray_open: bool = False
    plate: PlateState = field(default_factory=PlateState)
    lock: threading.Lock = field(default_factory=threading.Lock, repr=False)
    zone: ZoneLock = field(default_factory=ZoneLock, repr=False)
    #: Places other machines add to the bench (milestone 11), e.g. "centrifuge": a check the
    #: arm calls before it reaches into that place. It returns None when the arm may reach in,
    #: or a short reason why not ("the centrifuge lid is closed"). See drivers/template.py.
    place_guards: dict[str, Callable[[], str | None]] = field(default_factory=dict, repr=False)
    #: Called with a short event name when something worth showing changes,
    #: e.g. "volumes" after the OT-2 fills the plate (the MuJoCo arm tints the wells).
    listeners: list[Callable[[str], None]] = field(default_factory=list, repr=False)

    def place_blocked(self, place: str) -> str | None:
        """Why the arm may not reach into `place` right now (None: it may)."""
        guard = self.place_guards.get(place)
        if guard is None:
            return None
        try:
            return guard()
        except Exception as exc:  # a broken guard blocks, it never waves the arm through
            return f"{place} could not say whether it is safe ({exc})"

    def notify(self, event: str) -> None:
        for listener in list(self.listeners):
            try:
                listener(event)
            except Exception:
                pass  # listeners only update displays; they must never break a machine's step
