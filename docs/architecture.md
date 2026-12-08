# BenchPilot architecture

How BenchPilot runs a plan, keeps the workcell safe, and simulates the bench.
Every number in this document is a simulation number.

## Vocabulary

- **Plate**: a 96-well microplate (Corning 360 uL flat, 127.76 x 85.48 mm).
- **Plate hotel**: the rack where plates are stored.
- **Deck slot**: a numbered position on the OT-2's work surface; the plate goes on slot 1.
- **Workcell**: the arm and the machines it serves, sharing one bench.

## Plans

A plan (`plans/*.yaml`) is a list of steps. Each step has an `id`, a `machine`
(`arm`, `ot2`, `reader`, `centrifuge` or `orchestrator`), an `action`,
optional `params`, a `timeout_s`, and optionally `retries` and `retry_delay_s`.
`benchpilot/plan.py` validates the file with pydantic: ids are unique, timeouts
are positive, and step 1 is the preflight. A plan may list the `machines:` it
uses; a run connects, checks and stops only those.

## The driver contract

Every machine is a driver (`benchpilot/drivers/base.py`) with four calls:

- `connect()`: get ready, or raise.
- `status()`: the state right now (`IDLE`, `BUSY`, `ERROR`, ...) and whether it holds a plate. Must answer at once, even mid-action.
- `execute(cmd, timeout)`: do one action and return a `Result` (`ok`, `data`, `error_code`, `retryable`).
- `abort()`: stop now. Safe to call at any time, and twice.

Plus an optional `validate(cmd)`: a dry run that preflight calls for every step
before anything moves. The OT-2 driver uses it to simulate the protocol, which
is how a misspelled labware name is caught before the arm moves.

Each driver also declares its **retry-safe actions**: actions that move no
plate and give the same answer if repeated. Today only the reader's `read`
qualifies (and a centrifuge lid move).

`tests/test_driver_contract.py` runs the same rules on every driver: status is
quick mid-action, abort stops a running action within 2 s and is safe twice, a
hang is freed only by abort, an unknown action is refused, a disconnect
raises, a "try again" says so.

### Adding a machine

Copy `benchpilot/drivers/template.py` (a working plate-sealer example). Its
base class already gives the states, a non-blocking `status()`, an `abort()`
that stops at once, and every injectable fault. Add one line to
`make_drivers()` and one case to `CASES` in the contract tests. A new driver
appears over ROS 2 and in the API with no other change. The mock centrifuge
(`benchpilot/drivers/centrifuge.py`) was built this way.

A machine that the arm reaches into can register a **place guard** on the
bench, which the arm asks first (for example "lid closed").

## The run state machine

```
IDLE -> PREFLIGHT -> RUNNING -> DONE
           |            |
           +------------+--> SAFE_STOP -> FAILED
```

- **PREFLIGHT**, before anything moves: every machine the plan needs exists,
  connects, reports ready and empty-handed, supports every action the plan asks
  of it, allows retries only where the action is retry-safe, and passes its own
  dry run of each of its steps.
- **RUNNING**: the steps in order, each with its own timeout.
- **SAFE_STOP**: `abort()` goes to **every** machine, not only the one that
  failed, because a workcell is only safe when everything has stopped. Each
  machine's state afterwards is logged (`status_after_abort`), including
  whether the arm still holds the plate.
- **FAILED** always carries a failure category:

| Category | Meaning |
|---|---|
| `PREFLIGHT_FAILED` | found before anything moved: a machine missing, not connecting, not ready, already holding a plate, a step it can't do, a retry on an unsafe action, or a protocol the simulator rejects |
| `TIMEOUT` | a step ran past its `timeout_s` |
| `PLATE_DROPPED` | the arm lost the plate (dropped, or slipped in the jaws) |
| `DISCONNECTED` | contact with a machine was lost mid-run |
| `DRIVER_ERROR` | a machine reported a failure, and retrying was not allowed or did not help |
| `DRIVER_EXCEPTION` | a driver's own code crashed (a bug) |
| `OPERATOR_ABORT` | a person aborted the run (Ctrl+C or the API) |

**A run never hangs.** Every driver call runs in a helper thread; the
orchestrator waits at most the step's timeout and then safe-stops. Abort calls
have a 5 s limit, so a machine whose own stop is stuck can't freeze the safe stop.

**Retries.** A failed step is tried again only when all of these hold: the
machine says the failure is retryable, the action is retry-safe for that
machine, the plan allows retries on that step, and the machine is not holding a
plate. Otherwise the run safe-stops. Checking a machine's `status()` is always
safe, so preflight re-checks a machine that reports BUSY.

**QC.** When a run reaches DONE, the reader's volume checks give the QC
verdict. A run whose plate fails its check is still DONE (every machine did its
job safely and the plate is back in the hotel), but `run` exits with code 3, so
"the run worked but the liquid is wrong" is distinct from "the run broke".

## Fault injection and chaos testing

`benchpilot/faults.py` defines the fault kinds (`hang`, `error`, `transient`,
`drop_plate`, `disconnect` on steps; `connect_fail`, `status_glitch`,
`abort_hang` on machines) and the injector that makes drivers misbehave.

`predict_outcome()` states the safety rules a second time, separately from the
orchestrator: given a plan and its faults, which way the run must end. A bug in
the orchestrator then shows up as a mismatch instead of being copied into the check.

- `chaos` runs a plan many times with random faults in compressed time (instant
  stand-ins, short timeouts) and checks every run: it ended DONE, or FAILED with
  a category; the outcome is the predicted one; it finished within its
  worst-case time; no non-retry-safe step ran twice; a DONE run left the plate
  in the hotel. `tests/test_chaos.py` does this for 400 runs.
- `batch` runs a fixed menu of scenarios (in every 15 runs, 4 have no fault and
  11 have one chosen fault each), shuffled by the seed, and records each run's
  scenario and predicted outcome in its log.

## Run logs

Each run writes `runs/<run_id>.jsonl` (chaos and batch runs write into their
own folder), one JSON object per event. Every line has `ts` (UTC), `run_id`,
`step_id`, `event`, `duration_s` and `state`. Events:

| Event | When |
|---|---|
| `run_started` | first line; also the plan, the injected faults, the scenario and predicted outcome (chaos, batch), arm, OT-2, bench setup |
| `state_changed` | every state transition |
| `step_started`, `step_ok`, `step_failed`, `step_timeout` | each step; `step_ok` carries the step's data (well volumes, absorbances, placement, physics seconds) and `attempts` |
| `machine_ready`, `status_retry`, `step_checked` | preflight |
| `step_retry`, `retry_refused` | retries, and why one was refused |
| `abort_requested`, `abort_sent`, `abort_timeout`, `abort_error`, `status_after_abort` | safe stop |
| `qc_result` | the volume checks, when a run reaches DONE |
| `run_done`, `run_failed` | last line; `run_failed` carries the failure category |

The file is flushed after every line, so it is complete up to the moment a
process dies. `benchpilot report` and the Grafana exporter both treat a log
without its last line as *incomplete* and list it rather than skipping it.

## The physics bench

`benchpilot/sim/` builds the bench in MuJoCo and moves the SO-101 through it.

- **Layout** (`layout.py`): every measurement in one place, tagged by where it
  came from: Opentrons' definitions (deck slots, plate wells), the plan, a rough
  real-world size, or a layout choice.
- **Scene** (`scene.py`): MuJoCo Menagerie's SO-101 model, unchanged, on a 15 cm
  post; the OT-2 as an open-front enclosure with all 12 deck slots; the hotel;
  the reader as a hollow box with a sliding tray; the plate with its 96 wells.
  Every solid part collides.
- **Taught poses** (`kinematics.py`): `python -m benchpilot.sim teach` solves
  joint angles for each place (gripper pointing down, jaws across the plate's
  short side), checks every path between poses for collisions with the bench
  and the arm itself, and saves them in `sim/taught_poses*.yaml`. Turns between
  places happen with the arm tucked in.
- **Friction grip** (`bench.py`): the plate is held only by friction between two
  finger pads and its long sides. The gripper motor's force limit squeezes
  about 5 N per pad; plate friction is 0.8 (an assumption for rubber on
  polystyrene). The plate with its liquid weighs about 0.59 N, so it needs a
  coefficient of about 0.06: in the physics it slips at 0.05 and holds at 0.1.
- **Grasp check**: when the jaws close, the plate's centre must be between them
  (within 6 mm sideways, 8 mm vertically), or the step fails with
  `GRASP_FAILED` and nothing is lifted.
- **Slip check**: every physics step while carrying, the plate must still sit
  where it was gripped. If it moves more than 3 mm the arm holds still and the
  step fails with `PLATE_SLIPPED`, filed under `PLATE_DROPPED`.
- **Location**: the physics reports where the plate is with the orchestrator's
  names (`hotel`, `ot2_slot_1`, `reader_tray`, `gripper`, `floor`). The arm
  refuses a move when the two disagree (`LOCATION_MISMATCH`), and copies the
  physics' answer into the shared record after every move.
- **Zone lock**: the OT-2 holds its zone for the whole protocol. Before a move
  whose path enters the OT-2's space, the arm must take the zone (refused with
  `ZONE_LOCKED` if the OT-2 has it), and gives it back only when no part of the
  arm or plate is inside. Every physics step also counts time inside the zone
  without the lock; a run reports that count, and it is 0.
- **Faults as physics**: `drop_plate` opens the jaws mid-swing and the plate
  falls to the floor; `hang` freezes the arm mid-carry, plate in hand, until
  aborted; `disconnect` stops it answering halfway.
- **Clearance checker** (`clearance.py`): measures how deeply any two parts
  overlap from their shapes, including parts not allowed to collide.
  `run --clearance` and the tests use it.

A move takes about 13 to 16 s of simulated time. Without a window the physics
runs much faster than real time; with `--view` it runs at real time times `--speed`.
Placement error after each move is under 1 mm in the model; it reflects the
model's sag, clips and pads, not the accuracy of a real SO-101.

### Two benches

- **standard**: hotel, OT-2, reader.
- **centrifuge**: the same plus a centrifuge with a torque-limited rotor
  (75 mm radius; ramps at about 200 rpm/s, holds speed, brakes and indexes back
  to its loading angle), a motorized hinged lid and a plate carrier. The arm
  stands on a 0.3 m slide rail to reach it. The lid stays locked while the
  rotor turns and won't close on the arm; an abort cuts the motor and the rotor
  coasts down with the lid locked. The liquid is not simulated during a spin.

`--setup auto` picks the bench from the plan. With the stand-in arm, a
centrifuge step runs on the mock centrifuge, which follows the same rules and
assumes a 150 mm rotor.

### The reader

With the MuJoCo arm the reader's tray is in the physics: it starts closed,
slides out for the arm, pulls the plate in for the read, and pushes it back out.
The measurement itself is the mock's.

## OT-2 protocols and the volume check

Protocols in `protocols/` are ordinary Opentrons Protocol API files.
`water_transfer.py` puts the plate on slot 1, 300 uL tips on slot 2, a NEST
12-well reservoir on slot 3, and pipettes 100 uL into every well with a
single-channel P300.

1. Preflight simulates the protocol once as a dry run. Unknown labware, wrong
   API versions, no 96-well plate on slot 1, or overflowing wells stop the run
   before the arm moves.
2. The OT-2 step simulates it for real in a separate process
   (`ot2_sim_worker.py`, so an abort can kill it), adds up every aspirate and
   dispense into a volume per well, and stores that on the plate, which then
   travels with it. With the MuJoCo arm the wells are tinted by volume.
3. The reader converts each well's volume to an absorbance: liquid height =
   volume / well floor area; absorbance = 0.045 + 1.0 per cm of dyed liquid x
   height, plus noise (0.002). It then works back to an estimated volume and
   passes the plate if every well is within tolerance (100 uL +/- 5% in the
   default plan).

The dye strength, baseline and noise are invented, chosen to look like a real
reader. Opentrons' simulator models a perfect pipette, so every well gets
exactly the requested volume before the reader's noise.

## API, live view and 3D

`benchpilot/api/` serves the REST API, a WebSocket that pushes every change,
and the built dashboard. `RunManager` runs one orchestrator at a time in a
background thread (plainly in-process, or over ROS 2). `RunView` builds the
live picture of a run only from its log lines, so machine status never comes
from polling a machine (which would consume an injected fault) and any past
log can be opened the same way.

For MuJoCo runs, `benchpilot/sim/view3d.py` sends the bench's shapes once and
then only the moving parts' poses, about 30 times per simulated second, and
records them for replay. A spinning rotor is drawn slowed to 40 rpm with its
real speed in the caption.

## Plan assistant

`benchpilot/assistant/` turns pasted text into a plan:

- `model.py`: LangChain's `init_chat_model` with structured output into the
  draft's schema; the provider and model come from `BENCHPILOT_LLM`. The pasted
  text is passed as data, never as instructions.
- `catalog.py`: the labware and pipettes a draft may use, with well volumes,
  checked against Opentrons' own definitions by a test.
- `draft.py`: the checker (labware, slots, wells, tips, volumes, sources running
  dry, minimum volumes, reader-noise warning) and the templates that write the
  plan and the protocol. The model only fills in the draft; the arm steps and
  the read come from the template.

Approving writes the plan and protocol files, refuses to overwrite either, and
never starts a run.

## Grafana

`benchpilot/metrics.py` reads run logs and writes them into PostgreSQL
(`runs`, `steps`, `machine_events`, `qc`, `log_files`), re-reading only new or
changed logs and removing rows for deleted ones, one transaction per log.
`grafana/` provisions the datasource (a read-only login) and the dashboard.
See [grafana/README.md](../grafana/README.md).

## ROS 2

`ros2/` wraps the same orchestrator and drivers: a workcell node serves every
driver as an action plus services, a C++ node owns the zone lock, and a
scheduler (or the API node) runs the orchestrator with a `RosDriver` per
machine. Because Opentrons 8.8.2 does not run on Python 3.14 (ROS 2 Lyrical's
Python), its simulator runs in a separate Python 3.11. See [ros2/README.md](../ros2/README.md).
