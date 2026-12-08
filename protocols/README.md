# protocols/

OT-2 protocols, written for the Opentrons Python Protocol API.

| File | What it does |
|---|---|
| `water_transfer.py` | 100 uL of (dyed) water from a reservoir into all 96 wells of the plate on slot 1 |

Plans name a protocol in their `ot2` step; BenchPilot runs it in Opentrons' own simulator
(opentrons 8.8.2) and checks it in preflight before any machine moves. To check one by hand:

```bat
opentrons_simulate protocols\water_transfer.py
```

When you approve a draft in the plan assistant, its protocol is saved here as
`protocols/<name>.py`, next to its plan in `plans/<name>.yaml`. Deliberately broken
protocols used by the tests are in `tests/protocols/`.
