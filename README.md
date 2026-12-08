# BenchPilot

BenchPilot is an orchestrator for a small robotic lab workcell: a robot arm that
carries a 96-well plate between a liquid handler, a plate reader and a storage
rack. It reads a step-by-step plan from YAML, drives each machine through one
common driver contract, checks everything before anything moves, retries only
what is safe to repeat, and brings the whole cell to a safe stop when something
goes wrong.

> **Simulation only.** There is no real hardware. The arm is the SO-101 model in
> MuJoCo physics, the OT-2 runs in Opentrons' own simulator, and the plate
> reader is a mock. Every number BenchPilot prints, logs or charts is a
> simulation number, and every failure comes from a fault injected on purpose.

## Features

- **Plan-driven runs.** A YAML plan lists the steps (machine, action,
  parameters, timeout, retries). Plans are validated before anything runs.
- **One driver contract.** Every machine speaks `connect`, `status`,
  `execute`, `abort` (plus an optional dry-run `validate`). A new machine is a
  copy of `benchpilot/drivers/template.py` and must pass the shared contract tests.
- **Safety first.** A strict state machine (`IDLE → PREFLIGHT → RUNNING → DONE`,
  or `SAFE_STOP → FAILED`), per-step timeouts, retries only for retry-safe
  actions, an abort to every machine on any failure, and a failure category on
  every failed run.
- **Physics arm.** The SO-101 carries the plate in MuJoCo with a friction grip,
  a grasp check, a slip check every physics step, and a zone lock around the
  OT-2 so the arm and the pipette never share the deck.
- **Real OT-2 protocols.** Protocols are ordinary Opentrons Python files, dry-run
  in preflight and simulated for real in the step; the simulated volume in
  every well travels with the plate.
- **Volume QC.** The mock reader turns each well's volume into an absorbance
  reading (Beer-Lambert, with noise) and checks every well against the expected volume.
- **Fault injection and chaos testing.** Hangs, errors, glitches, dropped
  plates, disconnects and stuck aborts on demand; `chaos` runs hundreds of
  randomized runs and checks each one against an independent statement of the safety rules.
- **Run logs and reports.** Every run writes a JSON-lines event log. `report`
  summarizes a folder of logs; a Grafana dashboard tracks them over time.
- **REST API and web dashboard.** Start, watch and abort runs from the browser,
  with live steps, machine status, run history and a 3D view of the bench.
- **Plan assistant.** Paste a protocol in plain words; a language model drafts a
  plan, ordinary code checks it, and nothing is saved until a person approves it.
- **ROS 2.** The same workcell over ROS 2 Lyrical: steps as actions, the zone
  lock as a C++ service, run state and faults as topics.
- **CI.** Unit, headless physics, dashboard and ROS 2 tests on every push.

## Architecture

```
                 plan (YAML)                       browser: dashboard, 3D view, plan assistant
                     |                                              |
                     v                                              v
   CLI ------> Orchestrator  <------------------------------  REST API + WebSocket (FastAPI)
 run/chaos/      state machine, preflight,                    one run at a time
 batch           timeouts, safe retries, safe stop
                     |
                     |  connect / status / execute / abort / validate
     +---------------+----------------+----------------+-------------------+
     v               v                v                v                   v
  MuJoCo arm     OT-2 driver      plate reader     centrifuge        your machine
  (SO-101,       (Opentrons       (mock, tray      (mock, or rotor   (from the
   physics)       simulator)       in physics)      in physics)       template)
     \_______________ shared bench: plate location, wells, zone lock ____/
                     |
                     v
          runs/<run_id>.jsonl  --->  report (text + chart)
                                --->  exporter ---> PostgreSQL ---> Grafana
```

| Part | Where | What it does |
|---|---|---|
| Orchestrator | `benchpilot/orchestrator.py` | Runs a plan: preflight, each step with its timeout, retry rules, safe stop, QC verdict |
| Plans | `plans/`, `benchpilot/plan.py` | YAML plans, validated with pydantic |
| Drivers | `benchpilot/drivers/` | The machines: MuJoCo arm, OT-2 (Opentrons simulator), reader, centrifuge, fakes, template |
| Physics bench | `benchpilot/sim/` | MuJoCo scene, taught poses, inverse kinematics, grasp and slip checks, clearance checker |
| Faults | `benchpilot/faults.py` | Failure categories, fault injection, `predict_outcome()` (the safety rules, written independently) |
| Logs and reports | `benchpilot/runlog.py`, `report.py`, `metrics.py` | Event logs, the run report, the Grafana exporter |
| API | `benchpilot/api/` | FastAPI routes, live run view, WebSocket, 3D scene feed |
| Plan assistant | `benchpilot/assistant/` | Labware catalog, draft checker, LangChain model wiring |
| Dashboard | `dashboard/` | React + TypeScript + three.js; the built page is committed in `dashboard/dist` |
| ROS 2 | `ros2/` | Interfaces, C++ zone lock, workcell, scheduler and API nodes, launch files |
| Grafana | `grafana/` | Docker Compose stack: PostgreSQL, exporter, provisioned Grafana dashboard |

The design is described in more depth in [docs/architecture.md](docs/architecture.md).

## Quickstart

Requirements: Python 3.11 (3.10 also works; Opentrons 8.8.2 does not run on
3.12 or newer), and Git. Windows and Linux are both supported.

**Windows (Command Prompt)**

```bat
git clone https://github.com/Jugal-JG/BenchPilot.git benchpilot
cd benchpilot
py -3.11 -m venv .venv
.venv\Scripts\activate.bat
python -m pip install -r requirements.txt

python scripts\check_setup.py
python -m benchpilot run plans\water_run.yaml
```

**Linux / WSL (bash)**

```bash
git clone https://github.com/Jugal-JG/BenchPilot.git benchpilot
cd benchpilot
python3.11 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt

python scripts/check_setup.py
python -m benchpilot run plans/water_run.yaml
```

A run prints each event as it happens and ends with a summary:

```
RESULT: DONE in 7.02 s of computer time
QC:     PASS  (reader_read) 96 wells, expected 100 uL +/- 5%, measured mean 100.1 uL (min 98.3, max 102.0, CV 0.69%), 0 wells out of tolerance
ARM:          hotel -> ot2_slot_1  off by 0.69 mm (Opentrons deck x/y: +0.21, -0.65 mm), 16.0 s simulated
ARM:     ot2_slot_1 -> reader_tray off by 0.70 mm (bench x/y: -0.41, +0.56 mm), 13.9 s simulated
ARM:    reader_tray -> hotel       off by 0.66 mm (bench x/y: +0.12, -0.65 mm), 14.0 s simulated
ZONE:   arm inside the OT-2's space for 16.7 s simulated, 0 physics steps of that without the zone lock
PLATE:  hotel (orchestrator), hotel (MuJoCo physics)
LOG:    runs\20261206-051219-6f5c1e.jsonl
```

Full setup notes for Windows, WSL and ROS 2 are in [docs/setup.md](docs/setup.md).
The examples below use Windows paths (`plans\water_run.yaml`); on Linux use `/`.

## Usage

### Run a plan

```bat
python -m benchpilot run plans\water_run.yaml                    :: MuJoCo arm + Opentrons simulator + mock reader
python -m benchpilot run plans\water_run.yaml --view             :: watch it in a 3D window (real time; --speed 3 for faster)
python -m benchpilot run plans\water_run.yaml --arm fake --ot2 fake   :: instant stand-ins
python -m benchpilot run plans\water_spin_run.yaml               :: with a centrifuge spin before the read
python -m benchpilot run plans\water_run.yaml --protocol tests\protocols\water_transfer_80ul.py
```

`plans/water_run.yaml` has seven steps: preflight, arm hotel → OT-2 slot 1,
pipette 100 uL into all 96 wells, open the reader tray, arm OT-2 → reader,
read and check volumes, arm reader → hotel. `water_spin_run.yaml` adds a
centrifuge spin. The bench is picked from the plan (`--setup auto`); a plan
that uses the centrifuge gets the bench with the centrifuge and a rail-mounted arm.

Exit codes: `0` DONE (and QC passed), `1` FAILED, `2` bad input, `3` DONE but the plate failed its volume check.

### Inject faults

`--fault TARGET:KIND[:TIMES]`, where TARGET is a step id or a machine name.
Repeat `--fault` for several.

| Kind | Target | Effect | Usual outcome |
|---|---|---|---|
| `hang` | step | the machine stops answering until aborted (the arm freezes mid-carry) | `TIMEOUT` |
| `error` | step | a failure that retrying won't fix | `DRIVER_ERROR` |
| `transient` | step | "glitch, try again" | retried if the action is retry-safe, else `DRIVER_ERROR` |
| `drop_plate` | `move_plate` step | the plate falls halfway through the move | `PLATE_DROPPED` |
| `disconnect` | step | the connection is lost halfway through | `DISCONNECTED` |
| `connect_fail` | machine | `connect()` fails in preflight | `PREFLIGHT_FAILED` |
| `status_glitch` | machine | `status()` says BUSY a few times before IDLE | re-checked in preflight; `PREFLIGHT_FAILED` if it stays busy |
| `abort_hang` | machine | `abort()` itself gets stuck | the safe stop still finishes |

```bat
python -m benchpilot run plans\water_run.yaml --fault arm_ot2_to_reader:drop_plate
python -m benchpilot run plans\water_run.yaml --fault reader_read:transient:2
python -m benchpilot run plans\water_run.yaml --ot2 fake --fault ot2_run_protocol:disconnect
```

Faults on the OT-2 need the stand-in OT-2 (`--ot2 fake`): Opentrons' simulator
can't be made to fail on demand. Press `Ctrl+C` during a run for an `OPERATOR_ABORT` safe stop.

### Chaos tests, batches and reports

```bat
:: 300 runs with random faults, compressed time; checks every run against the safety rules
python -m benchpilot chaos plans\water_run.yaml --runs 300
python -m benchpilot chaos plans\water_run.yaml --runs 30 --arm mujoco

:: 45 runs with a fixed, chosen fault menu (4 of every 15 runs have no fault)
python -m benchpilot batch plans\water_run.yaml --runs 45 --seed 0 --runs-dir runs\batch-1

:: summarize any folder of logs: outcomes, Wilson 95% interval, failures by category,
:: step durations, unusable logs; saves a chart to runs\batch-1\report.png
python -m benchpilot report runs\batch-1
```

`chaos` writes to `runs\chaos-<time>` and `batch` to `runs\batch-<time>` unless
you pass `--runs-dir`. Because the failures are injected from a menu we chose,
a batch's success rate describes that menu, not a real workcell; the report
and its chart say so.

![Simulated runs report](docs/report_example.png)

### Dashboard and REST API

```bat
python -m benchpilot serve
```

Open http://localhost:8000 for the dashboard and http://localhost:8000/docs for
the interactive API. The server listens on `127.0.0.1` only.

The dashboard launches runs (plan, arm, OT-2, bench, faults, step timeout),
shows each step and machine live over a WebSocket, shows the failure category
the moment a run stops, lists the run history from the log files, and draws
the bench in 3D for MuJoCo runs, live or replayed. See [dashboard/README.md](dashboard/README.md).

| Route | What it does |
|---|---|
| `GET /api/plans` | the plans in `plans/` |
| `POST /api/runs` | start a run: `{"plan": "water_run"}` plus optional `faults`, `arm`, `ot2`, `setup`, `step_timeout_s`, `speed`, `arm_speed` |
| `GET /api/runs/current` | the current (or last) run: state, steps, machines, failure category |
| `POST /api/runs/current/abort` | abort it: the same safe stop as a timeout, ending in `OPERATOR_ABORT` |
| `GET /api/runs`, `GET /api/runs/{run_id}` | run history from the log files |
| `GET /api/runs/{run_id}/motion` | a MuJoCo run's recorded motion, for replay |
| `GET /api/sim/scene?setup=standard` | the bench's shapes for the 3D view |
| `/api/assistant/...` | the plan assistant (below) |

Only one run goes at a time; a second start gets `409 Conflict`.

```bat
curl -X POST http://127.0.0.1:8000/api/runs -H "Content-Type: application/json" -d "{\"plan\": \"water_run\", \"faults\": [\"arm_ot2_to_reader:drop_plate\"]}"
curl http://127.0.0.1:8000/api/runs/current
```

### Plan assistant

Paste a protocol in plain words, for example "put 50 uL of dyed water from
channel 1 of a NEST 12-well reservoir into every well of a Corning plate, then
check the volumes", and a language model fills in a structured draft: labware
per deck slot, pipette, transfers and the volume check. The draft is then
checked by ordinary code (`benchpilot/assistant/draft.py`): known labware only,
valid and unique slots, a 96-well plate on slot 1, tips that fit the pipette,
wells that exist, volumes a well can hold, sources that don't run dry, enough
tips, and a warning when the volume check would often fail on reader noise
alone. Arm moves and the read are added by a fixed template, not by the model.

Nothing happens on its own: you review the draft and the two files it would
write (a plan and an OT-2 protocol), tick that you've read them, and approve.
Approving only saves the files (never overwriting one) and never starts a run.

To turn it on, install the optional packages and set a model in `.env`:

```bat
python -m pip install -r requirements-llm.txt
copy .env.example .env
notepad .env
python -m benchpilot serve
```

`.env.example` is set up for Gemini 3.5 Flash-Lite
(`BENCHPILOT_LLM=google_genai:gemini-3.5-flash-lite`); paste your key after
`GOOGLE_API_KEY=`. Any LangChain chat model with structured output works the
same way, for example `anthropic:<model>`, `openai:<model>` or `ollama:<model>`
with that provider's package and key. `.env` is git-ignored; values already set
in your environment win over it, and BenchPilot never prints the key. Without
`BENCHPILOT_LLM` the assistant is off, and you can still write a draft by hand
and have it checked.

### ROS 2

The same workcell over ROS 2 Lyrical (Ubuntu 26.04, including WSL): every step
is a `MachineCommand` action with feedback and cancel, the OT-2 zone lock is a
C++ service, and run events, state and faults are topics.

```bash
bash ros2/setup_venvs.sh && source ros2/env.sh
cd ros2 && python -m colcon build && cd .. && source ros2/env.sh
ros2 launch benchpilot_ros workcell.launch.py plan:=$PWD/plans/water_run.yaml
ros2 launch benchpilot_ros api.launch.py          # the REST API and dashboard over ROS 2
```

Install steps, topics, launch arguments and tests: [ros2/README.md](ros2/README.md).

### Grafana dashboard

A Docker Compose stack in `grafana/` copies run logs into PostgreSQL every
10 seconds and serves a provisioned Grafana dashboard of chaos and batch
outcomes, whether each run ended as the safety rules predict, retries, timeouts
and aborts per machine, step timings, physics time of arm moves, and volume
checks. It needs Docker.

```bat
python -m benchpilot batch plans\water_run.yaml --runs 45
docker compose -f grafana/docker-compose.yml up -d --build
```

Open http://127.0.0.1:3000. Details: [grafana/README.md](grafana/README.md).
The dashboard is labelled as simulated: it shows how BenchPilot handled the
faults it was given, not how reliable a real workcell would be.

### The physics bench on its own

```bat
python -m benchpilot.sim run --headless                       :: one cycle, prints placement errors
python -m benchpilot.sim run --headless --clearance           :: also checks no arm part enters any bench part
python -m benchpilot.sim run --headless --plate-friction 0.03 :: a slippery plate: it slips, the arm stops
python -m benchpilot.sim view                                 :: watch it in a 3D window
python -m benchpilot.sim view --setup centrifuge              :: the bench with the centrifuge
python -m benchpilot.sim teach                                :: re-solve the taught poses after a layout change
```

## Testing

```bat
python -m pytest -q                  :: everything (a few minutes)
python -m pytest -q -m "not sim"     :: skip the tests that start Opentrons' simulator
python scripts\check_report_tests.py :: plants bugs in report.py and checks the tests catch them
```

The suite covers the orchestrator's normal path and every fault, 400 chaos runs
against `predict_outcome()`, the driver contract on every driver, the OT-2
protocol and volume arithmetic, the physics bench (placement, clearance, grasp,
friction grip, slip, zone lock, reader tray, centrifuge), the run report on
hand-made logs, the REST API and WebSocket, the plan assistant with a fake
model, the `.env` loader, and the Grafana exporter. The exporter's database
tests run when `BENCHPILOT_TEST_DATABASE_URL` points at a throwaway PostgreSQL
database (CI provides one).

CI (`.github/workflows/ci.yml`) runs on every push and pull request:

- **core**: the Python test suite on 3.11, with a PostgreSQL service for the exporter tests;
- **dashboard**: type check, tests, and a check that `dashboard/dist` matches its source;
- **ros**: ROS 2 Lyrical on Ubuntu 26.04: the core tests on Python 3.14, then `colcon build` and `colcon test`.

## Project layout

```
benchpilot/            the Python package: orchestrator, drivers, physics bench, API, assistant, reports
plans/                 YAML plans (water_run, water_spin_run)
protocols/             OT-2 protocols (Opentrons Python API)
sim/                   taught poses and the SO-101 model from MuJoCo Menagerie (Apache 2.0)
dashboard/             the web dashboard (React, TypeScript, three.js); dist/ is the built page
ros2/                  ROS 2 packages, setup script and environment
grafana/               Docker Compose stack for the Grafana dashboard
tests/                 pytest suite
scripts/               setup check, report mutation check, dashboard fixture recorder
docs/                  setup guide, architecture, example report chart
runs/                  run logs (created on first run, git-ignored)
```

## Limitations

- **Simulation only.** Nothing has run on a real SO-101, OT-2, reader or
  centrifuge. Placement errors, timings, volumes and absorbances come from the
  MuJoCo model, Opentrons' simulator and the mock reader's noise model.
- **Failures are injected.** With no faults injected every run ends DONE, so
  success rates and failure counts describe the chosen fault mix, not real
  reliability, uptime or time to detect a fault.
- **The pipette is perfect.** Opentrons' simulator moves exactly the requested
  volume; the reader adds made-up noise to that. The absorbance model (dye
  strength, baseline, noise) is invented to look plausible, not measured.
- **Simplified physics.** One friction coefficient for every contact, rigid
  plate, soft contacts that sink a fraction of a millimetre; the centrifuge's
  liquid is not simulated (the rotor and lid are).
- **The OT-2 does not move in 3D.** Its gantry and pipette are static shapes;
  only the volumes change.
- **The plan assistant drafts OT-2 liquid handling only**, from a fixed
  catalog of labware and pipettes, one plate per run.
- **Opentrons is pinned to 8.8.2**, the newest release that still simulates
  OT-2 protocols (9.x refuses them, 10.x fails to import on 3.10/3.11). Over
  ROS 2 it runs in its own Python 3.11 process.
