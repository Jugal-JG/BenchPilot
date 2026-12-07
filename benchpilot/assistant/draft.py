"""DraftPlan (what the model fills in), the validator, and turning an approved
draft into a plan file and an OT-2 protocol file.

The validator is plain Python and does not trust the model: every labware name,
slot, well and volume is checked against the catalog. Errors block approval;
warnings are shown but don't.
"""

from __future__ import annotations

import math
import re
from collections import defaultdict
from dataclasses import asdict, dataclass
from statistics import NormalDist
from typing import Any, Literal

import yaml
from pydantic import BaseModel, Field

from ..drivers.fake import DEFAULT_DYE_ABS_PER_CM, READER_NOISE_SD_ABS
from .catalog import DECK_SLOTS, LABWARE, PIPETTES, PLATE_SLOT

NAME_RE = re.compile(r"^[a-z][a-z0-9_]{2,40}$")
LABEL_RE = re.compile(r"^[\w .,+()%/-]{0,60}$")


# --- what the model fills in (structured output) -------------------------------------------


class LabwareItem(BaseModel):
    slot: int = Field(description="OT-2 deck slot 1-11. Slot 1 must hold the 96-well plate being filled.")
    load_name: str = Field(description="Opentrons load name, exactly as in the catalog")
    label: str = Field(default="", description="short human label, e.g. 'water + dye'")


class Transfer(BaseModel):
    source_slot: int = Field(description="the deck slot of the labware the liquid comes from")
    source_well: str = Field(description="the well it comes from, e.g. 'A1'")
    dest_wells: list[str] = Field(
        description="wells of the plate on slot 1 that receive the liquid, e.g. ['A1', 'B1'], "
                    "or ['all'] for every well")
    volume_ul: float = Field(description="microlitres into EACH destination well")
    new_tip: Literal["once", "always"] = Field(
        default="once", description="'once': one tip for this transfer; 'always': a fresh tip for every well")


class ReadSpec(BaseModel):
    wavelength_nm: int = Field(default=600, description="plate reader wavelength")
    tolerance_pct: float = Field(default=5, description="how far a well may be from its expected volume, in %")


class DraftPlan(BaseModel):
    """A BenchPilot run drafted from a written protocol: what goes on the OT-2 deck,
    what is pipetted where, and whether the plate reader checks the volumes after."""

    name: str = Field(description="short id in lower_snake_case, e.g. 'dye_half_plate'")
    description: str = Field(description="one sentence: what the run does")
    labware: list[LabwareItem] = Field(description="everything on the OT-2 deck, one entry per slot used")
    pipette: str = Field(description="pipette load name from the catalog")
    mount: Literal["left", "right"] = "left"
    transfers: list[Transfer] = Field(description="the pipetting steps, in order")
    read: ReadSpec | None = Field(default=None,
                                  description="check the volumes with the plate reader afterwards (usually yes)")
    assumptions: list[str] = Field(default_factory=list,
                                   description="anything the text did not say that you had to assume")


# --- the validator -----------------------------------------------------------------------


@dataclass
class Issue:
    level: Literal["error", "warning"]
    where: str
    message: str

    def __str__(self) -> str:
        return f"{self.level.upper()} {self.where}: {self.message}"

    def to_dict(self) -> dict[str, str]:
        return asdict(self)


def dest_wells(t: Transfer, plate_wells: list[str]) -> list[str]:
    if [w.strip().lower() for w in t.dest_wells] == ["all"]:
        return list(plate_wells)
    return [w.strip().upper() for w in t.dest_wells]


def well_totals(draft: DraftPlan) -> dict[str, float]:
    """uL each well of the slot 1 plate ends up with (only valid wells counted)."""
    plate = _labware_at(draft, PLATE_SLOT)
    wells = LABWARE[plate.load_name].wells() if plate and plate.load_name in LABWARE else []
    totals: dict[str, float] = defaultdict(float)
    for t in draft.transfers:
        for w in dest_wells(t, wells):
            if w in wells:
                totals[w] += t.volume_ul
    return dict(totals)


def check_draft(draft: DraftPlan, *, existing_plans: set[str] = frozenset()) -> list[Issue]:
    issues: list[Issue] = []

    def err(where: str, msg: str) -> None:
        issues.append(Issue("error", where, msg))

    def warn(where: str, msg: str) -> None:
        issues.append(Issue("warning", where, msg))

    if not NAME_RE.match(draft.name):
        err("name", f"'{draft.name}' is not a usable id: 3-41 characters, lower case letters, digits and _")
    elif draft.name in existing_plans:
        err("name", f"plans/{draft.name}.yaml already exists; pick another name")

    # deck: known labware, real slots, one item per slot, the plate on slot 1
    by_slot: dict[int, LabwareItem] = {}
    for i, lw in enumerate(draft.labware):
        where = f"labware[{i}] slot {lw.slot}"
        if lw.slot not in DECK_SLOTS:
            err(where, f"slot {lw.slot} is not a deck slot (1-11; 12 is the trash)")
            continue
        if lw.slot in by_slot:
            err(where, f"slot {lw.slot} already holds {by_slot[lw.slot].load_name}")
            continue
        if lw.load_name not in LABWARE:
            err(where, f"unknown labware '{lw.load_name}'; use one of: {', '.join(LABWARE)}")
        if not LABEL_RE.match(lw.label):
            err(where, "the label may only use letters, digits, spaces and . , + ( ) % / - (60 characters at most)")
        by_slot[lw.slot] = lw
    plate = by_slot.get(PLATE_SLOT)
    plate_lw = LABWARE.get(plate.load_name) if plate else None
    if plate is None:
        err("labware", f"slot {PLATE_SLOT} must hold the 96-well plate: the arm puts the plate there")
    elif plate_lw is not None and (plate_lw.kind != "plate" or plate_lw.n_wells != 96):
        err(f"labware slot {PLATE_SLOT}", f"{plate.load_name} is not a 96-well plate; the arm only carries one")

    # pipette and its tips
    pip = PIPETTES.get(draft.pipette)
    tip_racks = [lw for lw in by_slot.values() if lw.load_name in LABWARE and LABWARE[lw.load_name].kind == "tips"]
    if pip is None:
        err("pipette", f"unknown pipette '{draft.pipette}'; use one of: {', '.join(PIPETTES)}")
    else:
        wrong = [lw.load_name for lw in tip_racks if lw.load_name not in pip.tips]
        if wrong:
            err("labware", f"{', '.join(wrong)} don't fit {draft.pipette}; it takes {' or '.join(pip.tips)}")
        if not tip_racks:
            err("labware", f"no tip rack on the deck; {draft.pipette} needs {' or '.join(pip.tips)}")

    # transfers: sources, wells, volumes
    if not draft.transfers:
        err("transfers", "there is nothing to pipette")
    plate_wells = plate_lw.wells() if plate_lw else []
    drawn: dict[tuple[int, str], float] = defaultdict(float)
    tips_needed = 0
    too_much = False
    for i, t in enumerate(draft.transfers):
        where = f"transfers[{i}]"
        src = by_slot.get(t.source_slot)
        src_lw = LABWARE.get(src.load_name) if src else None
        if src is None:
            err(where, f"nothing on source slot {t.source_slot}")
        elif src_lw is not None:
            if src_lw.kind == "tips":
                err(where, f"slot {t.source_slot} holds tips, not liquid")
            elif t.source_slot == PLATE_SLOT:
                err(where, "the source can't be the plate being filled")
            elif t.source_well.strip().upper() not in src_lw.wells():
                err(where, f"{src.load_name} has no well '{t.source_well}' (it has {src_lw.wells()[0]}"
                           f"..{src_lw.wells()[-1]})")
        if not (t.volume_ul > 0) or math.isinf(t.volume_ul):
            err(where, f"volume must be more than 0 uL (got {t.volume_ul})")
            continue
        wells = dest_wells(t, plate_wells)
        if not wells:
            err(where, "no destination wells")
        bad = [w for w in wells if plate_wells and w not in plate_wells]
        if bad:
            err(where, f"the plate has no well(s) {', '.join(bad[:6])}{'...' if len(bad) > 6 else ''}")
        if len(set(wells)) != len(wells):
            warn(where, "a destination well is listed twice; it gets the volume twice")
        if plate_lw and t.volume_ul > plate_lw.max_ul:
            too_much = True
            err(where, f"impossible volume: {t.volume_ul:g} uL into each well, but a well of "
                       f"{plate.load_name if plate else 'the plate'} holds at most {plate_lw.max_ul:g} uL")
        if pip is not None:
            if t.volume_ul < pip.min_ul:
                err(where, f"{t.volume_ul:g} uL is below what {draft.pipette} can measure "
                           f"({pip.min_ul:g}-{pip.max_ul:g} uL); use a smaller pipette")
            per_well = math.ceil(t.volume_ul / pip.max_ul)
            tips_needed += 1 if t.new_tip == "once" else len(wells) * per_well
            if per_well > 1:
                warn(where, f"{t.volume_ul:g} uL is more than {draft.pipette} holds ({pip.max_ul:g} uL), "
                            f"so each well takes {per_well} trips")
        drawn[(t.source_slot, t.source_well.strip().upper())] += t.volume_ul * len(wells)

    # totals: a well can't overflow, a source can't run dry, tips can't run out
    if plate_lw and not too_much:  # several transfers that add up to too much
        over = {w: v for w, v in well_totals(draft).items() if v > plate_lw.max_ul}
        if over:
            w, v = next(iter(over.items()))
            err("transfers", f"impossible volume: well {w} would get {v:g} uL in total, more than the "
                             f"{plate_lw.max_ul:g} uL it holds ({len(over)} well(s) overflow)")
    for (slot, well), total in drawn.items():
        src = by_slot.get(slot)
        src_lw = LABWARE.get(src.load_name) if src else None
        if src_lw and src_lw.kind != "tips" and total > src_lw.max_ul:
            err("transfers", f"slot {slot} well {well} would have to give {total:g} uL, "
                             f"but it holds at most {src_lw.max_ul:g} uL")
    if pip is not None and tip_racks and tips_needed > 96 * len(tip_racks):
        err("transfers", f"needs {tips_needed} tips, but {len(tip_racks)} rack(s) hold {96 * len(tip_racks)}")

    if draft.read is not None:
        totals = set(well_totals(draft).values())
        if len(totals) > 1:
            warn("read", "wells get different volumes, so the reader can't check them against one expected "
                         "volume; the plan will have no volume check")
        if len(totals) == 1 and plate_lw is not None and plate_lw.floor_mm2 and next(iter(totals)) > 0:
            note = noise_note(next(iter(totals)), len(well_totals(draft)), draft.read.tolerance_pct,
                              plate_lw.floor_mm2)
            if note:
                warn("read", note)
        if not (0 < draft.read.tolerance_pct <= 50):
            err("read", "tolerance must be between 0 and 50 %")
        if not (300 <= draft.read.wavelength_nm <= 1000):
            err("read", "wavelength must be 300-1000 nm")
    return issues


def noise_note(volume: float, n_wells: int, tolerance_pct: float, floor_mm2: float) -> str | None:
    """A warning when the simulated reader's noise alone would fail the check in more
    than 1 % of runs (every well must land inside the tolerance)."""
    noise_ul = READER_NOISE_SD_ABS * 10 * floor_mm2 / DEFAULT_DYE_ABS_PER_CM  # 1 sd, in uL

    def fail_rate(tol: float) -> float:
        z = volume * tol / 100 / noise_ul
        return 1 - (1 - 2 * NormalDist().cdf(-z)) ** n_wells

    rate = fail_rate(tolerance_pct)
    if rate <= 0.01:
        return None
    need = next((t for t in range(math.ceil(tolerance_pct), 51) if fail_rate(t) <= 0.01), None)
    fix = f"a {need} % tolerance brings that under 1 %" if need else "even 50 % is not enough: use more volume"
    return (f"the simulated reader's noise is about {noise_ul:.2f} uL per well in this plate, so about "
            f"{100 * rate:.0f} % of runs would fail a {tolerance_pct:g} % check on {volume:g} uL in "
            f"{n_wells} wells on noise alone; {fix}")


def has_errors(issues: list[Issue]) -> bool:
    return any(i.level == "error" for i in issues)


def _labware_at(draft: DraftPlan, slot: int) -> LabwareItem | None:
    return next((lw for lw in draft.labware if lw.slot == slot), None)


# --- an approved draft -> files ----------------------------------------------------------


def read_params(draft: DraftPlan) -> dict[str, Any] | None:
    """The reader step's params, or None when there is no single volume to check."""
    if draft.read is None:
        return None
    totals = well_totals(draft)
    if len(set(totals.values())) != 1:
        return None
    plate = LABWARE[_labware_at(draft, PLATE_SLOT).load_name]  # type: ignore[union-attr]
    wells = [w for w in plate.wells() if w in totals]
    expected = next(iter(totals.values()))
    return {"wavelength_nm": draft.read.wavelength_nm,
            "wells": "all" if len(wells) == plate.n_wells else wells,
            "expected_volume_ul": round(expected, 3), "tolerance_pct": draft.read.tolerance_pct,
            "dye_abs_per_cm": 1.0}


def render_protocol(draft: DraftPlan) -> str:
    """The OT-2 protocol for a checked draft. Every value goes in as a Python literal
    (repr), so nothing the model wrote can become code."""
    plate = LABWARE[_labware_at(draft, PLATE_SLOT).load_name]  # type: ignore[union-attr]
    lines = [
        f'"""OT-2 protocol for the BenchPilot plan {draft.name}.',
        "",
        "Drafted by BenchPilot's plan assistant from pasted text, checked by its validator",
        "and approved by a person before it was saved. Simulation only.",
        '"""',
        "",
        "from opentrons import protocol_api",
        "",
        f"metadata = {{'protocolName': {draft.name!r}, 'description': {draft.description[:200]!r}}}",
        "requirements = {'robotType': 'OT-2', 'apiLevel': '2.20'}",
        "",
        "",
        "def run(protocol: protocol_api.ProtocolContext) -> None:",
    ]
    names = {}
    for lw in sorted(draft.labware, key=lambda x: x.slot):
        var = f"slot_{lw.slot}"
        names[lw.slot] = var
        label = f", {lw.label!r}" if lw.label else ""
        lines.append(f"    {var} = protocol.load_labware({lw.load_name!r}, {lw.slot}{label})")
    racks = ", ".join(names[lw.slot] for lw in sorted(draft.labware, key=lambda x: x.slot)
                      if LABWARE[lw.load_name].kind == "tips")
    lines.append(f"    pipette = protocol.load_instrument({draft.pipette!r}, {draft.mount!r}, tip_racks=[{racks}])")
    for t in draft.transfers:
        wells = dest_wells(t, plate.wells())
        dest = f"{names[PLATE_SLOT]}.wells()" if wells == plate.wells() else \
            f"[{names[PLATE_SLOT]}[w] for w in {wells!r}]"
        src = f"{names[t.source_slot]}[{t.source_well.strip().upper()!r}]"
        lines.append(f"    pipette.transfer({float(t.volume_ul)!r}, {src}, {dest}, new_tip={t.new_tip!r})")
    return "\n".join(lines) + "\n"


def render_plan_yaml(draft: DraftPlan, protocol_path: str) -> str:
    """The plan: the same workcell steps as water_run, with this protocol and check."""
    totals = well_totals(draft)
    uniform = next(iter(totals.values())) if len(set(totals.values())) == 1 else None
    ot2_params: dict[str, Any] = {"protocol": protocol_path}
    if uniform is not None:
        ot2_params["fake_volume_ul"] = round(uniform, 3)  # what the stand-in OT-2 pretends to dispense
    steps: list[dict[str, Any]] = [
        {"id": "preflight", "machine": "orchestrator", "action": "preflight", "timeout_s": 10, "retries": 2,
         "retry_delay_s": 1, "description": "Check every machine is present, connected, idle, and can do its "
                                             "planned actions (the OT-2 protocol is simulated here first)."},
        {"id": "arm_hotel_to_ot2", "machine": "arm", "action": "move_plate",
         "params": {"source": "hotel", "destination": "ot2_slot_1"}, "timeout_s": 20,
         "description": "Arm puts the empty plate on OT-2 deck slot 1."},
        {"id": "ot2_run_protocol", "machine": "ot2", "action": "run_protocol", "params": ot2_params,
         "timeout_s": 60, "description": f"OT-2 runs {protocol_path}."},
    ]
    read = read_params(draft)
    if read is not None:
        steps += [
            {"id": "reader_open_tray", "machine": "reader", "action": "open_tray", "timeout_s": 5,
             "description": "Plate reader slides its tray out."},
            {"id": "arm_ot2_to_reader", "machine": "arm", "action": "move_plate",
             "params": {"source": "ot2_slot_1", "destination": "reader_tray"}, "timeout_s": 20,
             "description": "Arm moves the plate onto the reader tray."},
            {"id": "reader_read", "machine": "reader", "action": "read", "params": read, "timeout_s": 15,
             "retries": 2, "retry_delay_s": 0.5,
             "description": "Reader checks each filled well's volume (simulated absorbance)."},
            {"id": "arm_reader_to_hotel", "machine": "arm", "action": "move_plate",
             "params": {"source": "reader_tray", "destination": "hotel"}, "timeout_s": 20,
             "description": "Arm returns the plate to the hotel."},
        ]
    else:
        steps.append({"id": "arm_ot2_to_hotel", "machine": "arm", "action": "move_plate",
                      "params": {"source": "ot2_slot_1", "destination": "hotel"}, "timeout_s": 20,
                      "description": "Arm returns the plate to the hotel (no volume check: see the plan's notes)."})
    doc = {"name": draft.name, "description": draft.description[:300], "steps": steps}
    head = ("# Drafted by BenchPilot's plan assistant from pasted protocol text, checked by its\n"
            "# validator and approved by a person. Simulation only.\n")
    if draft.assumptions:
        head += "# The assistant assumed:\n" + "".join(f"#   - {_one_line(a)}\n" for a in draft.assumptions[:10])
    return head + "\n" + yaml.safe_dump(doc, sort_keys=False, width=100)


def _one_line(text: str) -> str:
    return " ".join(str(text).split())[:150]
