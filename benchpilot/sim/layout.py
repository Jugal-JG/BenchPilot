"""Where everything on the simulated bench is. ALL NUMBERS HERE ARE SIMULATION NUMBERS.

Units: metres and radians. World frame: z up, origin at the arm's base on the
table top (z = 0). The arm's zero pose points along +x.

Where the numbers come from:
  [opentrons]  read from Opentrons' own deck / labware definitions (same files
               the OT-2 simulator uses), so the bench agrees with the Opentrons side
  [plan]       given in the BenchPilot plan
  [approx]     my approximation of the real object; good enough for a simulation,
               not measured
  [layout]     a free choice of where to put things on the bench, picked so the
               SO-101 can reach every location
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from functools import lru_cache

MM = 0.001

# --- the plate [plan] footprint, [opentrons] height and wells ------------------------
PLATE_LOAD_NAME = "corning_96_wellplate_360ul_flat"
PLATE_X = 127.76 * MM  # [plan] long side (ANSI/SLAS standard). Opentrons' definition says 127.76 too.
PLATE_Y = 85.48 * MM  # [plan] short side. Opentrons' definition says 85.47 (0.01 mm smaller).
PLATE_Z = 14.22 * MM  # [opentrons] height of this Corning plate
PLATE_MASS = 0.060  # [approx] kg: empty plate ~50 g + 9.6 g of liquid

# A nest (slot, tray, shelf) is the 128 x 86 mm area from Opentrons' deck definition.
NEST_X = 128.0 * MM  # [opentrons] slot 1 boundingBox xDimension
NEST_Y = 86.0 * MM  # [opentrons] slot 1 boundingBox yDimension
CLIP_H = 3.0 * MM  # [approx] height of the corner clips that hold a plate in a nest
CLIP_T = 2.0 * MM  # [approx] clip wall thickness
CLIP_L = 12.0 * MM  # [approx] length of each arm of an L-shaped corner clip
# [approx] extra room between the clips and the 128 x 86 mm outline, per side. Real clips have a
# sloped lead-in that guides a slightly-off plate down; these simple boxes do not, so they get room.
CLIP_GAP = 1.0 * MM

# --- the OT-2 -----------------------------------------------------------------------
DECK_Z = 0.020  # [approx] height of the OT-2 deck surface above the table
# Opentrons deck coordinates (mm, x = left->right seen from the front, y = front->back)
# are mapped onto the bench: the OT-2 faces the arm, so deck +y points along world +x
# and deck +x points along world -y. Deck (0, 0) lands here:
DECK_ORIGIN = (0.177, 0.064)  # [layout] chosen so slot 1's centre is 0.22 m straight ahead of the arm
# Enclosure: [approx] an OT-2 is roughly 63 cm wide, 57 cm deep, 66 cm tall.
ENCLOSURE_DECK_X = (-118.5, 511.5)  # mm in deck x: the 393 mm of slots, centred in 630 mm
ENCLOSURE_DECK_Y = (-30.0, 540.0)  # mm in deck y: front frame 30 mm in front of the slots
ENCLOSURE_H = 0.66
WALL_T = 0.02

# --- the arm [layout] -----------------------------------------------------------------
# The SO-101 can only point its gripper straight down when the gripper is below about
# its own shoulder height, so the arm stands on a pedestal above the work surfaces.
ARM_BASE_Z = 0.15

# --- hotel and reader [layout] [approx] --------------------------------------------
HOTEL_CENTER = (0.05, 0.22)  # top nest of the plate hotel, to the arm's front-left
HOTEL_SEAT_Z = 0.060  # top of the hotel's top shelf
READER_TRAY_OPEN = (0.05, -0.22)  # tray nest when the tray is slid out, to the arm's front-right
READER_SEAT_Z = 0.040
# The reader's housing (the green box) sits behind the open tray, further along -y. With the tray
# open, the plate's far edge is at y = -0.263 and, while placing the plate there, the arm's moving
# jaw reaches y = -0.296 (it closes across the plate's short side, which points at the housing).
# Milestone 5 review: the housing's front used to be at y = -0.26, so the jaw went 36 mm into it.
READER_FRONT_Y = -0.32  # front face of the housing: ~24 mm clear of the jaw's furthest reach
READER_DEPTH = 0.16  # front face to back face
READER_HALF_X = 0.09  # half its width (along x)
READER_H = 0.13  # height
# The housing is hollow behind a front slot that the tray (with the plate on it) slides into.
READER_SLOT_HALF_X = 0.075  # the tray and its clips are 0.068 wide each side of centre: 7 mm room
READER_SLOT_Z = (0.028, 0.066)  # tray underside 0.036, plate top 0.054: 8 mm below, 12 mm above
READER_BACK_T = 0.02  # back wall thickness
# How far the tray slides in to close: far enough that the whole plate is inside the housing
# (closed, the plate's near edge is 17 mm behind the front face). Was 0.11 before the housing moved back.
READER_TRAY_TRAVEL = 0.16


def deck_to_world(dx_mm: float, dy_mm: float) -> tuple[float, float]:
    """Opentrons deck coordinates (mm) -> bench world x, y (m)."""
    return DECK_ORIGIN[0] + dy_mm * MM, DECK_ORIGIN[1] - dx_mm * MM


@lru_cache(maxsize=None)
def ot2_slots() -> dict[str, tuple[float, float, float, float]]:
    """[opentrons] every OT-2 deck slot as (x0_mm, y0_mm, width_mm, depth_mm), from
    Opentrons' own deck definition (ot2_standard, schema 5)."""
    from opentrons_shared_data.deck import load as load_deck

    deck = load_deck("ot2_standard", 5)
    cutouts = {c["id"]: c["position"] for c in deck["locations"]["cutouts"]}
    fixtures = {f["id"]: f for f in deck["cutoutFixtures"]}
    slots = {}
    for area in deck["locations"]["addressableAreas"]:
        if not area["id"].isdigit():
            continue
        # find which cutout this area sits in, via the fixture that provides it
        for fx in fixtures.values():
            for cutout_id, areas in fx.get("providesAddressableAreas", {}).items():
                if area["id"] in areas and cutout_id in cutouts:
                    off = area["offsetFromCutoutFixture"]
                    pos = cutouts[cutout_id]
                    bb = area["boundingBox"]
                    slots[area["id"]] = (pos[0] + off[0], pos[1] + off[1], bb["xDimension"], bb["yDimension"])
    return dict(sorted(slots.items(), key=lambda kv: int(kv[0])))


@lru_cache(maxsize=None)
def plate_wells() -> dict[str, tuple[float, float, float]]:
    """[opentrons] well name -> (x, y, diameter) in metres, measured from the plate's
    centre (x along the long side, y along the short side, A row at +y)."""
    from opentrons_shared_data.labware import load_definition

    d = None
    for version in (3, 2, 1):
        try:
            d = load_definition(PLATE_LOAD_NAME, version)
            break
        except Exception:
            continue
    if d is None:
        raise RuntimeError(f"Opentrons labware definition for {PLATE_LOAD_NAME} not found")
    cx, cy = d["dimensions"]["xDimension"] / 2, d["dimensions"]["yDimension"] / 2
    return {name: ((w["x"] - cx) * MM, (w["y"] - cy) * MM, w["diameter"] * MM) for name, w in d["wells"].items()}


def ot2_zone() -> tuple[tuple[float, float, float], tuple[float, float, float]]:
    """[layout] The OT-2's working space as a box (low corner, high corner) in world metres:
    everything inside its frame, from the open front up to the back wall, from the deck
    up to the roof. The arm may only be in here while it holds the OT-2 zone lock."""
    (ex0, ex1), (ey0, ey1) = ENCLOSURE_DECK_X, ENCLOSURE_DECK_Y
    front_x, left_y = deck_to_world(ex0, ey0)  # deck x maps to world -y, deck y to world +x
    back_x, right_y = deck_to_world(ex1, ey1)
    return ((front_x, right_y + WALL_T, DECK_Z), (back_x - WALL_T, left_y - WALL_T, ENCLOSURE_H - WALL_T))


@dataclass(frozen=True)
class Nest:
    """A place a plate can sit. `yaw` is the direction of the plate's long side."""

    name: str
    x: float
    y: float
    seat_z: float  # top of the surface the plate sits on
    yaw: float

    @property
    def plate_center_z(self) -> float:
        return self.seat_z + PLATE_Z / 2

    @property
    def short_axis(self) -> tuple[float, float]:
        """Direction the gripper closes along (across the plate's 85 mm side)."""
        return -math.sin(self.yaw), math.cos(self.yaw)


def nests() -> dict[str, Nest]:
    """The three plate locations, named exactly like the orchestrator's world
    (benchpilot/drivers/world.py): hotel, ot2_slot_1, reader_tray."""
    x0, y0, w, d = ot2_slots()["1"]
    sx, sy = deck_to_world(x0 + w / 2, y0 + d / 2)
    return {
        "hotel": Nest("hotel", *HOTEL_CENTER, HOTEL_SEAT_Z, 0.0),
        # On the deck the plate's long side runs along deck x = world -y, A1 at the back-left.
        "ot2_slot_1": Nest("ot2_slot_1", sx, sy, DECK_Z, -math.pi / 2),
        "reader_tray": Nest("reader_tray", *READER_TRAY_OPEN, READER_SEAT_Z, math.pi),
    }
