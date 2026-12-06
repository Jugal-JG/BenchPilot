OT-2 protocol files: Python scripts written for the Opentrons Protocol API.

- `water_transfer.py`: 100 uL of (dyed) water into all 96 wells of the plate on slot 1.

BenchPilot runs them through Opentrons' simulator (opentrons 8.8.2). To check one by hand:

    opentrons_simulate protocols\water_transfer.py

Broken examples used by the tests live in `tests/protocols/`.
