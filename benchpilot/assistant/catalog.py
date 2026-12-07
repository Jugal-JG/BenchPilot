"""The labware and pipettes the assistant may use, with the numbers the validator
checks against. Each value is copied from Opentrons' own definitions
(opentrons 8.8.2); tests/test_assistant.py compares them with those definitions
whenever Opentrons is installed.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Literal

ROWS_8 = "ABCDEFGH"


@dataclass(frozen=True)
class Labware:
    kind: Literal["plate", "reservoir", "tips"]
    rows: str  # row letters, e.g. "ABCDEFGH"
    columns: int
    max_ul: float  # what one well (or tip) holds
    text: str
    well_diameter_mm: float | None = None  # plates: what the simulated reader's volume model uses

    @property
    def n_wells(self) -> int:
        return len(self.rows) * self.columns

    @property
    def floor_mm2(self) -> float | None:
        return math.pi * (self.well_diameter_mm / 2) ** 2 if self.well_diameter_mm else None

    def wells(self) -> list[str]:
        """Column by column, like Opentrons: A1, B1, ... H1, A2, ..."""
        return [f"{r}{c}" for c in range(1, self.columns + 1) for r in self.rows]


LABWARE: dict[str, Labware] = {
    "corning_96_wellplate_360ul_flat": Labware("plate", ROWS_8, 12, 360, "Corning 96-well plate, 360 uL flat", 6.86),
    "nest_96_wellplate_200ul_flat": Labware("plate", ROWS_8, 12, 200, "NEST 96-well plate, 200 uL flat", 6.85),
    "nest_96_wellplate_100ul_pcr_full_skirt": Labware("plate", ROWS_8, 12, 100, "NEST 96-well PCR plate, 100 uL", 5.34),
    "biorad_96_wellplate_200ul_pcr": Labware("plate", ROWS_8, 12, 200, "Bio-Rad 96-well PCR plate, 200 uL", 5.46),
    "nest_12_reservoir_15ml": Labware("reservoir", "A", 12, 15000, "NEST 12-channel reservoir, 15 mL each"),
    "usascientific_12_reservoir_22ml": Labware("reservoir", "A", 12, 22000, "USA Scientific 12-channel reservoir, 22 mL each"),
    "nest_1_reservoir_195ml": Labware("reservoir", "A", 1, 195000, "NEST 1-well reservoir, 195 mL"),
    "agilent_1_reservoir_290ml": Labware("reservoir", "A", 1, 290000, "Agilent 1-well reservoir, 290 mL"),
    "opentrons_96_tiprack_20ul": Labware("tips", ROWS_8, 12, 20, "Opentrons tips, 20 uL"),
    "opentrons_96_filtertiprack_20ul": Labware("tips", ROWS_8, 12, 20, "Opentrons filter tips, 20 uL"),
    "opentrons_96_tiprack_300ul": Labware("tips", ROWS_8, 12, 300, "Opentrons tips, 300 uL"),
    "opentrons_96_filtertiprack_200ul": Labware("tips", ROWS_8, 12, 200, "Opentrons filter tips, 200 uL"),
    "opentrons_96_tiprack_1000ul": Labware("tips", ROWS_8, 12, 1000, "Opentrons tips, 1000 uL"),
    "opentrons_96_filtertiprack_1000ul": Labware("tips", ROWS_8, 12, 1000, "Opentrons filter tips, 1000 uL"),
}


@dataclass(frozen=True)
class Pipette:
    min_ul: float
    max_ul: float
    tips: tuple[str, ...]  # tip racks that fit it
    text: str


PIPETTES: dict[str, Pipette] = {
    "p20_single_gen2": Pipette(1, 20, ("opentrons_96_tiprack_20ul", "opentrons_96_filtertiprack_20ul"),
                               "single-channel, 1-20 uL"),
    "p300_single_gen2": Pipette(20, 300, ("opentrons_96_tiprack_300ul", "opentrons_96_filtertiprack_200ul"),
                                "single-channel, 20-300 uL"),
    "p1000_single_gen2": Pipette(100, 1000, ("opentrons_96_tiprack_1000ul", "opentrons_96_filtertiprack_1000ul"),
                                 "single-channel, 100-1000 uL"),
}

#: The arm puts the plate on deck slot 1 and takes it from there; slot 12 is the trash.
PLATE_SLOT = 1
DECK_SLOTS = range(1, 12)


def catalog_text() -> str:
    """The catalog as the model sees it in its instructions."""
    lines = ["Labware (load name: what it is):"]
    lines += [f"  {name}: {lw.text}, {lw.kind}, wells {lw.wells()[0]}..{lw.wells()[-1]}" for name, lw in LABWARE.items()]
    lines.append("Pipettes (load name: range; tips that fit):")
    lines += [f"  {name}: {p.text}; tips {', '.join(p.tips)}" for name, p in PIPETTES.items()]
    return "\n".join(lines)
