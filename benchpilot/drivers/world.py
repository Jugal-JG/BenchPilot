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

# Named places a plate can be.
HOTEL = "hotel"
OT2_SLOT_1 = "ot2_slot_1"
READER_TRAY = "reader_tray"
GRIPPER = "gripper"  # in the arm's hand, mid-move
FLOOR = "floor"  # dropped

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


@dataclass
class FakeWorld:
    plate_location: str = HOTEL
    reader_tray_open: bool = False
    plate: PlateState = field(default_factory=PlateState)
    lock: threading.Lock = field(default_factory=threading.Lock, repr=False)
