"""TEST CASE (wrong on purpose): pipettes 80 uL instead of 100 uL.

The protocol is valid, so preflight passes and the run completes, but the
plate reader's volume check must FAIL.

Original description: put 100 uL of water into every well of a 96-well plate.

This file is written for the Opentrons Python Protocol API. On a real OT-2
you would upload it in the Opentrons App; here BenchPilot runs it through
Opentrons' own simulator, which checks it and logs every pipette movement.

Deck layout (the OT-2 deck has numbered slots 1-11; slot 12 is the trash):
    slot 1  96-well plate (the arm places it here, and takes it away after)
    slot 2  box of 96 disposable pipette tips, 300 uL size
    slot 3  12-channel reservoir holding the water (with a tracer dye, so the
            plate reader can check volumes)
    left mount: single-channel pipette that holds 20-300 uL
"""

from opentrons import protocol_api

metadata = {
    "protocolName": "BenchPilot water transfer",
    "description": "100 uL water from reservoir column 1 into all 96 wells (simulation only).",
}
requirements = {"robotType": "OT-2", "apiLevel": "2.20"}

VOLUME_UL = 80


def run(protocol: protocol_api.ProtocolContext) -> None:
    plate = protocol.load_labware("corning_96_wellplate_360ul_flat", 1, "assay plate")
    tips = protocol.load_labware("opentrons_96_tiprack_300ul", 2)
    reservoir = protocol.load_labware("nest_12_reservoir_15ml", 3, "water + tracer dye")
    pipette = protocol.load_instrument("p300_single_gen2", "left", tip_racks=[tips])

    # One tip for the whole job is fine: the source is always the same water.
    pipette.transfer(VOLUME_UL, reservoir["A1"], plate.wells(), new_tip="once")
