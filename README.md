# BenchPilot

BenchPilot is a **simulation-only** controller for a small robotic lab bench
(a "workcell"). There is no real hardware. A Python program, the
**orchestrator**, reads a step-by-step plan from a YAML file and tells three
machines what to do, one step at a time:

| Machine | What it is in real life | What we use for now | Later |
|---|---|---|---|
| `arm` | SO-101, a small robot arm (5 joints + a gripper) that carries plates around | **the SO-101 model in MuJoCo physics**, driven by the orchestrator (milestone 5); a 1-second fake is still there for fast tests (`--arm fake`) | (done) |
| `ot2` | Opentrons OT-2, a robot that pipettes liquid into plates | **Opentrons' own simulator** runs the real protocol file | (done) |
| `reader` | a plate reader, which shines light through each well and measures how much is absorbed | a mock that turns the volume in each well into an absorbance number, plus noise | stays a mock |

A **plate** is a plastic tray with many small wells (96 is common) that hold
samples. The **plate hotel** is a rack where plates are stored. A **deck slot**
is a numbered position on the OT-2's work surface.

## Status

- [x] **Milestone 0**: Python 3.11 environment with mujoco, opentrons, pydantic, pytest
- [x] **Milestone 1**: orchestrator, driver contract, fake machines, run logs, tests
- [x] **Milestone 2**: fault injection (timeout, dropped plate, disconnect, ...), safe retries, chaos testing
- [x] **Milestone 3**: OT-2 protocol run by Opentrons' simulator; reader checks the volume in every well
- [x] **Milestone 4**: MuJoCo bench: the SO-101 arm moves the plate hotel -> OT-2 slot 1 -> reader -> hotel
- [x] **Milestone 5**: MuJoCo arm wired in as a driver, with a zone lock around the OT-2, a grasp check, faults as physics, and wells tinted by volume
  (plus a fix round: the jaws no longer sink into the plate and the arm no longer passes through the reader; see "Milestone 5 fixes")
- [x] **Milestone 6**: run report: a batch of simulated runs with a chosen fault mix, and a report (success rate, failures by category, step times) with one chart
- [x] **Milestone 7**: ROS 2 version (Lyrical, in WSL Ubuntu 26.04): steps as actions, the OT-2 zone lock as a C++ service, run states and faults as topics, one launch file. See [ros2/README.md](ros2/README.md)
- [x] **Milestone 8**: REST API on this computer: list plans, start a run, watch it, abort it; one run at a time; plain Python or over ROS 2
- [x] **Milestone 9**: dashboard in the browser (React + TypeScript): launch with faults, live steps and machines over a WebSocket, failure category, run history. See [dashboard/README.md](dashboard/README.md)
- [x] **Milestone 10**: plan assistant (LangChain): pasted protocol text becomes a draft plan; a checker rejects impossible labware, slots and volumes; a person approves before anything is saved, and it never starts a run
- [x] **Milestone 11**: CI on every push (GitHub Actions: unit, headless sim, dashboard and ROS 2 tests); a driver template with contract tests every driver passes; a mock centrifuge built from it, with a spin step in `plans/water_spin_run.yaml`
- [x] **Milestone 12**: friction grip: the plate is held only by friction between two finger pads (no weld); with too little friction it slips, the grasp check catches it every physics step and the run goes to a safe stop. See "The friction grip (milestone 12)"
- [x] **After milestone 12**: two physics benches, with and without a MuJoCo centrifuge (real rotor and lid; the water stays a mock), picked from the plan or by hand; and a 3D view of the bench in the dashboard, beside the steps and the log, live or replayed. See "Two benches: with and without the centrifuge" and "The 3D bench in the dashboard"

## How to run it (Windows, Command Prompt)

To set up milestones 8 to 12 on your laptop (Ubuntu in WSL, or Windows), see
[docs/RUN_ON_YOUR_COMPUTER.md](docs/RUN_ON_YOUR_COMPUTER.md).

All commands are run from this folder (`benchpilot\`), in Command Prompt
(for example VS Code's terminal set to "Command Prompt").

```bat
:: every new terminal: turn on the virtual environment
.venv\Scripts\activate.bat

:: Milestone 0 checks
:: prints versions, runs a tiny physics test
python scripts\check_setup.py
:: should open an empty 3D viewer window; close it when done
python -m mujoco.viewer
:: should print the simulator's help text
opentrons_simulate --help

:: run the whole plan: MuJoCo arm + Opentrons' simulator + mock reader
python -m benchpilot run plans\water_run.yaml

:: the same, watching the MuJoCo bench in a 3D window (real time, about 50 s; --speed 3 for 3x faster)
python -m benchpilot run plans\water_run.yaml --view

:: the old 1-second fake arm instead of the physics
python -m benchpilot run plans\water_run.yaml --arm fake

:: run the tests (about 2 minutes; add  -m "not sim"  to skip the Opentrons-simulator tests)
python -m pytest -v

:: Milestone 4: the MuJoCo bench on its own, without the orchestrator
:: no window; prints where the plate went and how far off
python -m benchpilot.sim run --headless
:: the same, also checking every physics step that no part of the arm is inside any bench part (about 20 s)
python -m benchpilot.sim run --headless --clearance
:: the same, in a 3D window, at real speed (~45 s)
python -m benchpilot.sim view
:: milestone 12: a slippery plate (friction 0.03): it slips on the way up and the arm stops
python -m benchpilot.sim run --headless --plate-friction 0.03
python -m benchpilot.sim view --plate-friction 0.03
```

The plan run prints each event as it happens and ends with a summary like
this (every number is a simulation number):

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

### ROS 2 (milestone 7)

The same plan, run over ROS 2 Lyrical Luth inside WSL (Ubuntu 26.04). Every step
is a ROS 2 action (with feedback, and cancel on timeout), the OT-2 zone lock is a
service in its own C++ node, and the run's states and faults are published as
topics. The simulation itself is unchanged. Everything for this, including the
exact install steps, is in [ros2/README.md](ros2/README.md). In short, inside Ubuntu:

```bash
bash ros2/setup_venvs.sh && source ros2/env.sh
cd ros2 && python -m colcon build && cd .. && source ros2/env.sh
ros2 launch benchpilot_ros workcell.launch.py plan:=$PWD/plans/water_run.yaml
```

Opentrons' simulator (8.8.2) does not run on Python 3.14, which ROS 2 Lyrical uses,
so over ROS it runs in its own Python 3.11 process (`BENCHPILOT_OT2_PYTHON`). On
Windows nothing changes: all commands above in Command Prompt work as before.

### The REST API (milestone 8)

A small web service (FastAPI) on your own computer that starts, watches and aborts
runs. It listens on `127.0.0.1` only, so nothing outside your computer can reach it.
Nothing is hosted anywhere.

| Route | What it does |
|---|---|
| `GET /api/plans` | the plans in `plans\` |
| `POST /api/runs` | start a run: `{"plan": "water_run"}` plus optional `faults`, `arm` (`mujoco`/`fake`), `ot2` (`sim`/`fake`), `step_timeout_s`, `speed`, `arm_speed` (the MuJoCo arm's pace, e.g. `1` for real time), `setup` (`auto`/`standard`/`centrifuge`) |
| `GET /api/sim/scene?setup=standard` | the bench's shapes for the 3D view (`centrifuge` for the other bench) |
| `GET /api/runs/{run_id}/motion` | a MuJoCo run's recorded motion, for replay |
| `GET /api/runs/current` | the run that is going (or the last one): state, current step, each step, each machine, failure category |
| `POST /api/runs/current/abort` | abort it: the same safe stop as a timeout, and the run ends `FAILED`, `OPERATOR_ABORT` |
| `GET /api/runs`, `GET /api/runs/{run_id}` | run history from the log files, and any one run |

**One run at a time**: a second start while a run is going gets `409 Conflict`. The
machines' status comes from the run's own log lines, not from asking the machines
(asking would use up an injected fault and change the run you are watching).

Two ways to run it, with the same API and the same orchestrator underneath:

- **Plain Python** (Windows Command Prompt, or Ubuntu): `python -m benchpilot serve`
- **Over ROS 2** (Ubuntu): `ros2 launch benchpilot_ros api.launch.py` starts the zone lock,
  the workcell and the API in one terminal; see [ros2/README.md](ros2/README.md).

Either way, open http://localhost:8000/docs in your browser to try every route by
clicking. From a second terminal (Command Prompt; Windows 10 and 11 have `curl`):

```bat
:: terminal 1: start the API (Ctrl+C stops it)
python -m benchpilot serve

:: terminal 2
curl http://127.0.0.1:8000/api/plans
curl -X POST http://127.0.0.1:8000/api/runs -H "Content-Type: application/json" -d "{\"plan\": \"water_run\"}"
curl http://127.0.0.1:8000/api/runs/current
curl -X POST http://127.0.0.1:8000/api/runs/current/abort
curl http://127.0.0.1:8000/api/runs/current

:: a run with a fault you choose: the arm drops the plate on its second move
curl -X POST http://127.0.0.1:8000/api/runs -H "Content-Type: application/json" -d "{\"plan\": \"water_run\", \"faults\": [\"arm_ot2_to_reader:drop_plate\"]}"
```

(In Ubuntu's bash the JSON goes in single quotes: `-d '{"plan": "water_run"}'`.)

The abort is the orchestrator's own: `Orchestrator.request_abort()` stops waiting for the
machine at once (it does not wait for the step's timeout), tells every machine to abort,
and logs `abort_requested` and `run_failed` with `OPERATOR_ABORT`. The water run takes
about 6 s of computer time, so to watch an abort land mid-move, add the fault
`arm_hotel_to_ot2:hang` with `"step_timeout_s": 60`: the arm freezes halfway, and the
abort ends the run in about a second, with the arm still holding the plate (simulated).

### The dashboard (milestone 9)

Start the API as above (`python -m benchpilot serve`, or `ros2 launch benchpilot_ros api.launch.py`)
and open **http://localhost:8000** in your browser. Pick a plan, add a fault if you like
(e.g. *step arm_ot2_to_reader* → *drop_plate*), and press **Launch run**: the steps turn
from waiting to running to ok as the run goes, each machine shows its status, and if
the run stops, its failure category (e.g. `PLATE_DROPPED`) appears in red at once.
**Abort** stops a run that is going. The history lists every log in `runs\`; click one
to open it. The page is already built, so this needs no Node.js; to change the page,
see [dashboard/README.md](dashboard/README.md).

### The plan assistant (milestone 10)

Paste a protocol in plain words ("put 50 uL of dyed water from channel 1 of a NEST
12-well reservoir into every well of a Corning plate, then check the volumes") and a
language model turns it into a **draft**: the labware on each deck slot, the pipette,
the transfers and the volume check. The draft is then checked by ordinary code, not
by the model (`benchpilot/assistant/draft.py`):

- every labware name is one BenchPilot knows (`benchpilot/assistant/catalog.py`, checked
  against Opentrons' own definitions by a test), every slot is 1 to 11 and used once,
  and slot 1 holds the 96-well plate the arm carries;
- the tips fit the pipette, and every source well and destination well exists;
- **volumes are possible**: no well gets more than it holds (a Corning well holds
  360 uL, so 500 uL is rejected with "impossible volume: 500 uL into each well, but a
  well of corning_96_wellplate_360ul_flat holds at most 360 uL"), no source runs dry,
  no volume is below the pipette's minimum, and there are enough tips;
- a warning if the volume check would often fail on reader noise alone: the mock
  reader's noise is about 0.74 uL (1 sd) in a Corning well (simulated), so 50 uL at
  ±5 % fails about 7 % of runs; the warning suggests a wider tolerance.

Nothing happens on its own. You read the draft and both files it would save (the plan
in `plans\` and the OT-2 protocol in `protocols\`), tick that you've read them and press
**Approve and save**. Approving only writes the two files (it never overwrites one), and
never starts a run: the new plan shows up under Launch, and you start it yourself. A
draft with any error can't be approved; you can edit it (as JSON) and check it again.
The pasted text is handed to the model as data, never as instructions, and the
protocol file is written by BenchPilot's own template, not by the model.

**Plugging in a model (the `.env` file).** BenchPilot doesn't pick a provider; the
committed `.env.example` is set up for Google's Gemini 3.5 Flash-Lite
(`BENCHPILOT_LLM=google_genai:gemini-3.5-flash-lite`). Install the two optional
packages once, copy the template to `.env`, paste your key after `GOOGLE_API_KEY=`
(get one in Google AI Studio), and start the API. Windows, Command Prompt:

```bat
cd C:\Users\jugal\Desktop\Projects\Robots\benchpilot
.venv\Scripts\activate.bat
python -m pip install -r requirements-llm.txt
copy .env.example .env
notepad .env
python -m benchpilot serve
```

Ubuntu (WSL), plain Python or ROS 2:

```bash
cd ~/benchpilot
source ros2/env.sh
python -m pip install -r requirements-llm.txt
cp .env.example .env
nano .env                               # paste the key after GOOGLE_API_KEY=, then Ctrl+O, Enter, Ctrl+X
python -m benchpilot serve              # or: ros2 launch benchpilot_ros api.launch.py
```

At startup the console names what it loaded, never the values, and whether the
assistant is on, for example:

```text
Settings: loaded BENCHPILOT_LLM, GOOGLE_API_KEY from .env (values not shown)
Plan assistant: on (google_genai:gemini-3.5-flash-lite)
```

The rules: `.env` is git-ignored (only `.env.example`, which has no key, is committed);
anything already set in your environment wins over `.env`; an empty line like
`GOOGLE_API_KEY=` counts as not set; Notepad's encoding and line ends are fine.
`python -m benchpilot serve` and the ROS 2 api node read `.env` from the project
folder; other commands don't need it. BenchPilot never stores or logs the key, and
masks it as `***` if a provider's error message ever contains it. The provider's
package reads it from the environment.

Other providers work the same way: install their LangChain package and set their
own key, for example `langchain-anthropic` with `ANTHROPIC_API_KEY` and
`BENCHPILOT_LLM=anthropic:the-model-name`, `langchain-openai` with `OPENAI_API_KEY`
and `BENCHPILOT_LLM=openai:the-model-name`, or `langchain-ollama` with
`BENCHPILOT_LLM=ollama:the-model-name` for a model on your own computer (no key).
You can still use plain `set NAME=value` (Ubuntu: `export NAME=value`) instead of
`.env`. The model must support structured output (LangChain's
`with_structured_output`). The tests use a fake model; loading Gemini 3.5 Flash-Lite
with these versions is tested, but no real request has been sent from here.

Without `BENCHPILOT_LLM` the assistant is off: the dashboard says how to turn it on,
and you can still write a draft by hand and have it checked. The routes:

| Route | What it does |
|---|---|
| `GET /api/assistant` | whether a model is set up, and which |
| `POST /api/assistant/drafts` | `{"text": "..."}`: the model drafts a plan; the answer has the draft, its errors and warnings, and both files it would save |
| `POST /api/assistant/check` | `{"draft": {...}}`: check a draft you wrote or edited (no model needed) |
| `POST /api/assistant/drafts/{id}/approve` | `{"approve": true}`: save the two files; refused if the draft has errors or the files exist; never starts a run |

### The friction grip (milestone 12)

Until milestone 11 the plate was locked to the gripper by a weld (a
constraint that makes two bodies move as one). Now nothing locks it: the
plate is held only by friction between two finger pads and its long sides,
like a real gripper. Every number below is a simulation number (MuJoCo's soft
contacts and one assumed friction coefficient), not a measurement of a real
SO-101 or a real plate.

What changed in the model (`sim/scene.py`):

- **Finger pads**: one thin rubber-like pad on each jaw (16 x 4 x 8.5 mm),
  standing 1 mm proud, so only the pads touch the plate. Without them, the
  edge of the jaw's own shape wedged the plate's top edge and held it even
  with almost no friction, which would have hidden a slip.
- **Plate friction**: 0.8 (`PLATE_FRICTION`, an assumption: rubber on
  polystyrene is somewhere around 0.5 to 1). The plate's friction decides
  every contact it is in.
- **Gripper force limit**: the gripper motor is limited to 0.35 N m, which
  squeezes the plate with about 5 N per pad. The taught grip aims 1.5 mm past
  touching; the force limit stops the jaw on the plate.
- The jaws close across the plate's short side (85 mm), as before.

How much friction is enough: the plate weighs about 0.59 N with its liquid,
and two pads squeeze with about 5.2 N each, so it needs a friction coefficient
of at least 0.59 / (2 x 5.2), about 0.06. At 0.8 it holds with a margin of
about 14x. In the physics it slips at 0.05 and holds at 0.1.

What changed in the moves (`sim/kinematics.py`, `sim/bench.py`):

- **Coming down beside the plate**: the arm now stops 3 mm outside the plate's
  edge ("beside") before the last few millimetres down, so the fixed pad
  doesn't catch the plate's top edge. `teach` checks this approach with the
  jaws open and the plate in its nest (closest 0.4 mm). There are now 8 moves
  per place, 24 paths checked.
- **Slip check**: when the jaws have closed and stopped, the code notes where
  the plate sits in the gripper. Every physics step while carrying, it checks
  the plate is still there. If it has moved more than 3 mm, the arm holds
  still where it is, the plate is left to come to rest, and the move fails with
  `PLATE_SLIPPED`. The orchestrator files that under the plate-dropped failure
  category: no retry, every machine told to stop.
- The IK now also weights the plate's turn (yaw), so it sits square in the
  reader's tray clips; the poses were re-taught.

```bat
:: normal run: also prints how far the plate moved in the jaws
python -m benchpilot.sim run --headless
:: too little friction: the plate slips on the lift, the arm stops (exit code 1)
python -m benchpilot.sim run --headless --plate-friction 0.03
```

Results (simulation numbers): over a full cycle the plate moves at most
0.6 mm in the jaws. It ends off by about 0.7 mm at each place (it was about
0.3 mm with the weld: the plate is now pressed against the fixed pad, which
sits 0.4 mm from where the plate stood), flat, and turned less than 1 degree.
With friction 0.03 the plate slips as the arm lifts and is left in the hotel.
With friction taken away halfway through a carry, the plate falls to the
floor and the arm stops within a few physics steps.

**Still simplified**: one friction number for everything, no wear or
dirt, no deforming plate; MuJoCo's contacts are soft, so the pads sink into
the plate a fraction of a millimetre; the slip limit (3 mm) is a choice.

### Adding a machine: the driver template and the centrifuge (milestone 11)

Every machine is a driver that speaks the same four calls (`connect`, `status`,
`execute`, `abort`; see "Key ideas"). To add one, copy
`benchpilot/drivers/template.py`: it is a working example (a plate sealer) with the
six things to fill in, and its base class already gives the states, a `status()` that
never blocks, an `abort()` that stops at once, and every injectable fault. Then add one
line to `make_drivers()` and one case to `CASES` in `tests/test_driver_contract.py`,
which checks the rules every driver must follow (status is quick even mid-action, abort
stops a running action within 2 s and is safe twice, a hang is freed only by abort, an
unknown action is refused, a disconnect raises, a "try again" says so, ...). All six
drivers pass them: the three stand-ins, the template, the centrifuge and the MuJoCo arm.

The **mock centrifuge** (`benchpilot/drivers/centrifuge.py`) was built that way. It has
`open_lid`, `close_lid` and `spin` (rpm, duration, and `counterbalance: true`). Like a
real one, it spins only with the lid closed, a plate in and a balance plate opposite;
bad spin params fail preflight before anything moves; the arm won't reach in while the
lid is closed or the rotor turns; and an abort leaves the lid locked while the rotor
coasts to a stop. A spin is never repeated on its own (it isn't retry-safe); a lid is.
It reports the spin's simulated length and g-force (1000 rpm for 60 s: 70 s with ramps,
168 g with an assumed 150 mm rotor). All simulated.

`plans/water_spin_run.yaml` is the water run with a spin-down between the OT-2 and the
reader. With the stand-in arm it runs on this mock centrifuge:

```bat
python -m benchpilot run plans/water_spin_run.yaml --arm fake
```

With the MuJoCo arm it now runs on a centrifuge in the physics; see "Two benches"
below. Over ROS 2 the centrifuge is one more machine on the workcell node
(`/benchpilot/centrifuge/...`).

**How long it took**: with the template and the contract tests in place, the centrifuge
(driver, plan and its 19 tests) took about 3 minutes of my working time, and it ran
over ROS 2 with no change to the ROS nodes, the orchestrator or the API. The one change
to shared code came with the template: a *place guard* on the bench, which the arm asks
before reaching into a machine's place, so a new machine can say "lid closed".
One more small change: a run now connects, checks and stops only the machines its plan
names (`machines:`), so a plan without the centrifuge never touches it.

### Two benches: with and without the centrifuge

The MuJoCo bench comes in two setups, and you can use either:

- **standard**: the bench from milestone 4 (hotel, OT-2, reader), unchanged. `water_run` runs here.
- **centrifuge**: the same bench plus a centrifuge with real rigid-body physics: a
  motor-driven rotor (torque-limited, ramps up at about 200 rpm/s, holds its speed,
  brakes and turns back to its loading angle), a hinged lid with its own motor, and a
  carrier the plate sits in. `water_spin_run` runs here.

What is and isn't simulated: the rotor, the lid and the plate in the carrier are
physics. During the spin the plate is locked to its carrier, and the **liquid is not
simulated**: the water's volumes are still the mock's numbers. The rotor's radius is
75 mm, so 1000 rpm is about 84 g (the mock centrifuge assumes 150 mm, 168 g).

**Why the arm is on a rail in that setup**: the SO-101 on its post can't reach a fourth
machine, so in the centrifuge setup its post stands on a 0.3 m slide rail. To go to or
from the centrifuge it folds, slides, then moves on. Its poses for the other places
are the same as on the standard bench. The standard bench has no rail.

The centrifuge's rules are the mock's, now from the physics: the lid stays locked while
the rotor turns, it won't close on the arm, and an abort cuts the motor so the rotor
coasts down with the lid locked.

The run picks the bench from the plan (`--setup auto`: a plan that names the
centrifuge gets it), or you choose:

```bat
python -m benchpilot run plans/water_run.yaml
python -m benchpilot run plans/water_spin_run.yaml
python -m benchpilot run plans/water_run.yaml --setup centrifuge
python -m benchpilot.sim view --setup centrifuge
python -m benchpilot.sim run --headless --setup centrifuge
```

The first runs on the standard bench; the second picks the centrifuge bench; the third
runs the plain water run on the centrifuge bench (the centrifuge just stands there);
the last two show or run the cycle through the centrifuge on their own. On the
standard bench `water_spin_run` stops in preflight, before anything moves, because
there is no centrifuge. In the dashboard the **Bench** menu offers the same choice,
and over ROS 2 the workcell node takes it as its `setup` parameter.

### The 3D bench in the dashboard

Pick the MuJoCo arm in the dashboard and the bench appears in 3D beside the steps and
the log, labelled **SIMULATION**. The page draws it with three.js; the API sends the
bench's shapes once and then only the moving parts' positions, about 30 times per
simulated second, so it stays light over `localhost`. Drag to turn the view, scroll
to zoom. It works the same with `python -m benchpilot serve` and over ROS 2 (the
workcell node publishes the poses on `/benchpilot/bench/motion`).

- **Arm pace**: *real time* (the default, best for watching), *5×*, or *as fast as it can*.
- **Replay**: every run with the MuJoCo arm records its motion. Open a past run from
  the history, or press **Replay this run** when one ends: play, pause, drag the slider,
  or speed it up to 5× or 20×.
- **The rotor**: a spinning rotor is drawn slowed to 40 rpm (a screen can't show
  1000 rpm), and the caption gives the real speed. Once it slows it is drawn where the
  physics has it.
- **The reader's tray**: in a run with the MuJoCo arm the reader's tray is in the same
  physics. It starts closed, slides out for the arm, and for the read it pulls the plate
  into the reader, holds it there while it measures, and pushes it back out. The
  measurement is still the mock's (from the simulated volumes). A fault on the read
  happens before the tray moves, so the plate stays on the open tray; the tray won't
  close on the arm.
- Not moving in 3D: the OT-2's pipette (the Opentrons simulator has no motion) and the
  water (the wells change colour with the simulated volume).

The page uses two new npm packages, **three** 0.187.0 (the three.js library) and
**@types/three** 0.187.0 (its type definitions, only for building). The built page is
in `dashboard/dist`, so using the dashboard needs no Node.js or npm.

### CI (milestone 11)

`.github/workflows/ci.yml` runs on GitHub's computers on every push and pull request,
in three jobs: the core tests on Python 3.11 (unit tests and the headless sim tests:
MuJoCo with no window and Opentrons' simulator), the dashboard's type check and tests
plus a check that the committed `dashboard/dist` matches its source, and the ROS 2 job
(Lyrical on Ubuntu 26.04: the core tests on Python 3.14, then `colcon build` and
`colcon test`). Results are on the repository's **Actions** tab. Nothing is deployed.

### The run report (milestone 6)

Two new commands. `batch` runs the plan many times with faults we chose.
`report` reads every run log in a folder and sums them up.

```bat
:: 45 simulated runs with a fixed fault mix (about 45 s; add --arm fake for a 3-second version)
python -m benchpilot batch plans\water_run.yaml --runs 45 --seed 0 --runs-dir runs\batch-m6

:: the report: prints the numbers and saves a chart to runs\batch-m6\report.png
python -m benchpilot.report runs\batch-m6

:: the same thing, another way to type it, with the chart saved somewhere else
python -m benchpilot report runs\batch-m6 --chart my_chart.png

:: any folder of logs works, e.g. all your runs so far (subfolders are read too)
python -m benchpilot.report runs

:: check that the report's tests catch planted bugs (about 10 s)
python scripts\check_report_tests.py
```

**Read this before you read the numbers.** Every run is simulated: the arm is
the SO-101 in MuJoCo physics and the OT-2 and the reader are instant stand-ins.
The failures are **faults we injected on purpose**, from a fixed menu in
`benchpilot\batch.py`: in every 15 runs, 4 have no fault and 11 have one
chosen fault each (a hung OT-2, a dropped plate, a reader that glitches, and so
on). So the success rate is set by that menu. A batch of 45 runs ends DONE in
18 runs (40%) because 6 of the 15 menu entries are ones the safety rules
survive, not because a real workcell would fail 60% of the time. Nothing here
says anything about real hardware, real labs or real users. The chart and the
printed report both say this.

What the report shows:

- **Success rate**: runs that reached DONE, out of complete runs, with a
  [Wilson 95% interval](https://en.wikipedia.org/wiki/Binomial_proportion_confidence_interval#Wilson_score_interval)
  and the run count. The interval assumes each run is an independent random
  draw; with a fixed menu that isn't really true (each menu entry always ends
  the same way), so treat it as arithmetic, not as a claim about BenchPilot.
- **How the runs ended**: DONE or the failure category, with counts. A
  category this version doesn't know is still counted and named, never dropped.
- **What was injected**: each scenario and how its runs ended. The batch also
  checks every run against the safety rules' prediction and says if one differs.
- **Step durations**: for each step, the times it finished OK: median, the
  middle half (25th to 75th percentile) and min to max. These are seconds of
  computer time. The stand-in OT-2 and reader are instant, so only the arm's
  moves take measurable time. The report also shows the arm moves in MuJoCo's
  simulated seconds (physics time, not a real arm).
- **Logs it couldn't use**: counted and listed by name, never skipped quietly.
  *incomplete* means the run never wrote its last line (for example the
  program was killed); *corrupt* means unreadable or self-contradicting;
  *unknown* means a .jsonl file that isn't a BenchPilot log. These are left
  out of the success rate, and the report also prints what the rate would be
  if every one of them had been a failure.

An example chart from the 45-run batch above is in
`docs\milestone6_report_example.png`:

![Simulated runs report](docs/milestone6_report_example.png)

Logs from earlier runs still work, but runs made before milestone 6 don't say
which faults were injected, so they show as "not recorded".

### The MuJoCo arm in the plan (milestone 5)

`benchpilot\drivers\mujoco_arm.py` turns the milestone-4 physics bench into a
driver with the same four calls as every other machine, so the orchestrator
did not change. Each `move_plate` step is now a real physics move of the
SO-101 model: pick, carry, place. Every number it reports is a simulation number.

What it checks, **before** the arm moves:

- **Both sims agree on where the plate is.** The orchestrator keeps one
  record of the plate (`hotel`, `ot2_slot_1`, `reader_tray`, `gripper` or
  `floor`); the physics has its own answer. If they differ, the move is
  refused (`LOCATION_MISMATCH`), and if they differ at the start, preflight
  fails. After every move the physics' answer is copied into the record, so
  the OT-2 and the reader always see where the plate really is.
- **The plate is at the move's source** and the reader tray is open if the move uses it.
- **Zone lock.** The OT-2 and the arm share one "zone": the OT-2's working
  space (inside its frame, deck to roof). The OT-2 holds the zone for the
  whole time its protocol runs. Before a move, the arm checks its path; if the
  path goes into that space, it must take the zone first, and if the OT-2 has
  it the move is refused (`ZONE_LOCKED`). The arm gives the zone back only when
  the physics shows no part of it (or the plate it carries) still inside. In
  this layout **every** move passes in front of the OT-2's open front, even
  reader -> hotel, so the arm takes the zone for all three. After placing the
  plate on slot 1 the arm steps back out to its parking spot (folded at the
  hotel) so the OT-2 can start. Every physics step also records whether the arm
  was inside the zone without the lock; the run summary prints that count
  (`ZONE:` line), and it should always be 0.

And **during** the move: the **grasp check**. When the jaws close, the code
checks the plate's centre is really between them (within 6 mm sideways, 8 mm
up/down, simulation numbers) before locking the plate to the gripper. If not,
the step fails with `GRASP_FAILED` and nothing is lifted. After the move it
checks the plate is where it should be (`PLACE_FAILED` if not).

**Faults are physics now.** The same `--fault` options from milestone 2 work,
and you can watch them with `--view`:

- `drop_plate`: halfway through the swing the arm lets go; the plate falls,
  hits the floor, and the physics reports it at `floor` -> `PLATE_DROPPED`.
- `hang`: the arm freezes halfway, plate in hand, until the step's timeout
  -> `TIMEOUT`; after the safe stop the arm is still holding the plate.
- `disconnect`: the arm stops answering halfway -> `DISCONNECTED`.
- `error` / `transient`: reported before the arm moves -> `DRIVER_ERROR`.

```bat
python -m benchpilot run plans\water_run.yaml --view --speed 2 --ot2 fake --fault arm_ot2_to_reader:drop_plate
python -m benchpilot run plans\water_run.yaml --view --speed 2 --ot2 fake --fault arm_hotel_to_ot2:hang
```

**The plate fills up.** When the OT-2 step finishes, each of the 96 wells in
the MuJoCo plate is tinted by the volume Opentrons' log reports for it: grey
when empty, deeper blue with more liquid, full blue at 150 uL (a display
choice). With the 80 uL test protocol the wells are visibly paler.

**Timeouts.** A simulated move takes about 13 to 15 s of simulated time, so the
plan's arm steps now allow 20 s (they allowed 10 s for the 1-second fake). With
no window the physics runs much faster than real time (a whole plan takes a few
seconds); with `--view` it runs at real time x `--speed`.

### Milestone 5 fixes: the jaws in the plate, the arm in the reader

Watching the viewer showed two things that should not happen, and nothing in
the code had caught them. All numbers here are simulation numbers.

**What was wrong**

- **The jaws went into the plate.** The arm and the plate were set not to
  collide at all, and the jaws closed to a fixed width taken from the plate's
  nominal size. So at each pick the moving jaw closed up to 3.7 mm into the
  plate, and the physics never pushed back.
- **The arm went into the plate reader.** The reader's green box was drawn
  only: it had collisions switched off, and its front sat about 3 mm from the
  edge of the open tray. When the arm set the plate on the tray, its wrist and
  jaw went up to 36 mm inside the box.
- **Why the tests missed both.** The collision checks read MuJoCo's contact
  list, and MuJoCo only lists contacts between parts that are allowed to
  collide. A part with collisions off can be passed through without any test
  noticing.

**What changed**

- **The arm and the plate collide.** The jaws now close only until they touch
  the plate, then squeeze 0.2 mm more for grip. `teach` finds that closing for
  each place and saves it in `sim/taught_poses.yaml`. It also places the fixed
  jaw 0.4 mm from the plate's side, so it doesn't scrape it on the way down.
  The plate and the jaws use stiffer contacts, so a full squeeze sinks in less
  than 1 mm instead of about 1.5 mm.
- **Weld carry stays** (until milestone 12, which replaced it with a friction
  grip). Once the jaws touch and the grasp check passes, the plate is still
  locked to the gripper for the carry, as before.
- **The reader is a solid, hollow box** (base, roof, two sides and a back) with
  an open slot at the front for the tray. Every part of it collides. It moved
  6 cm further from the arm (front face from y = -0.26 m to -0.32 m), so its
  front is about 24 mm past the furthest the jaws reach when placing. The tray
  slides 16 cm instead of 11 cm, so the open position (where the arm puts the
  plate) is unchanged and the closed tray still carries the whole plate inside
  the box. The hotel, the OT-2 and slot 1 did not move.
- **Every solid bench part collides now**, including the OT-2's gantry and
  pipette and the hotel's stored plates. The only drawn-only parts left are the
  painted deck-slot outlines, which are flat markings. The arm's post is 2.5 mm
  lower, because the arm's own base mesh reaches 2.4 mm below its mounting point.
- **A clearance checker** (`benchpilot\sim\clearance.py`) measures how deeply
  any two parts overlap from their shapes, whether or not they are allowed to
  collide. `run --clearance` uses it at every physics step and prints the
  deepest overlap; the tests use it too.

**New tests** (in `tests\test_sim_bench.py`)

- At each pick, the jaws touch the plate but go in no more than 0.5 mm.
- Over a full cycle, no part of the arm, drawn or collision shape, goes more
  than 0.5 mm into any bench part, drawn-only parts included.
- With the plate exactly in its nest, the taught closing touches without sinking in.
- Closing the jaws to the old fixed width now stops at the plate instead of passing through it.
- Every solid bench part collides; the reader is at least 15 mm clear of the arm at the reader stop.
- The closed tray carries the plate into the reader without touching it.

Each bug was put back on purpose to check these tests catch it:

| Bug put back | Tests that fail |
|---|---|
| reader box at its old place, collisions off (the original bug) | the full-cycle clearance test (arm 32 mm inside the reader roof), the reader-clearance test, the collidable-parts test |
| reader box collisions off only | the collidable-parts test |
| reader box at its old place, collisions on | the reader-clearance test and the full plan (the arm now crashes into it) |
| arm and plate not colliding | the pass-through test, the collidable-parts test |
| jaws closing to the old fixed width | the jaw-overlap test, the full plan, slot-1 placement, the no-crash test |

**Results after the fix** (simulation numbers): the jaws go into the plate by
0.13 mm at the hotel, 0.07 mm at slot 1 and 0.10 mm at the reader (at most
0.13 mm over a whole cycle). No arm part goes into any bench part over a cycle.
The plate ends off by 0.26 mm at slot 1, 0.34 mm at the reader and 0.21 to
0.31 mm at the hotel.

**Still simplified**

- The plate was carried by a weld, not by friction (milestone 12 replaced it with a friction grip).
- The clearance check tests a mesh's corners (vertices) only, so a sharp box
  corner poking into the middle of a big mesh face could be missed. The meshes
  are dense and the bench parts are flat boxes, so this does not matter at the
  0.5 mm the tests allow.
- MuJoCo's default "all joints at zero" pose would put the jaw inside the OT-2's
  gantry. The code never uses it: the bench always starts at the arm's home pose.

### The OT-2 protocol and the volume check (milestone 3)

`protocols/water_transfer.py` is a real OT-2 protocol: the kind of Python
file you would upload to a real OT-2. It puts a 96-well plate in deck slot 1,
a box of pipette tips in slot 2 and a reservoir of water in slot 3, and
tells a single-channel pipette to put 100 uL into every well.

1. **Preflight** runs the protocol through Opentrons' simulator once as a
   dry run. Typos, unknown labware, wrong API versions, no 96-well plate on
   slot 1, or wells that would overflow all stop the run *before the arm moves*.
2. **The OT-2 step** runs the simulation for real. The simulator logs every
   pipette action ("Aspirating 100.0 uL from A1 of ... on slot 3", "Dispensing
   100.0 uL into B1 of ... on slot 1"). BenchPilot adds those up into
   *volume per well* and stores them on the plate, which then travels with it.
3. **The reader step** turns each well's volume into an absorbance reading and
   checks it. Real labs check pipetting this way by adding a harmless dye to
   the water: more liquid in a well means a taller column of dyed liquid, which
   absorbs more light (the Beer-Lambert law). The mock reader computes
   - liquid height = volume / well floor area (100 uL in this plate is about 2.7 mm),
   - absorbance = 0.045 (plastic and water) + 1.0 per cm of dyed liquid x height,
   - plus a little random noise, like a real instrument,

   then works backwards from the noisy absorbance to an estimated volume. The
   plate **passes** if every well is within 5% of 100 uL.

If the plate fails its check, the run is still **DONE**: the machines all did
their jobs safely, and the arm still puts the plate back. But it prints
`QC: FAIL` and the command exits with code 3, so a script can tell "the run
worked but the liquid is wrong" apart from "the run broke" (exit code 1).

```bat
:: a protocol with a misspelled labware name -> stopped in preflight, nothing moves
python -m benchpilot run plans\water_run.yaml --speed 5 --protocol tests\protocols\water_transfer_typo.py

:: a valid protocol that pipettes 80 uL instead of 100 -> DONE, but QC: FAIL (exit code 3)
python -m benchpilot run plans\water_run.yaml --speed 5 --protocol tests\protocols\water_transfer_80ul.py

:: skip the simulator and use the instant stand-in OT-2
python -m benchpilot run plans\water_run.yaml --ot2 fake
```

You can also run the simulator by itself on any protocol:
`opentrons_simulate protocols\water_transfer.py`.

**The reader's numbers are invented.** The absorbance formula (Beer-Lambert),
the dye strength (1.0 per cm), the 0.045 baseline and the noise (0.002) are
made-up simulation numbers, chosen to look like a real reader; nothing here was
measured. The pipette is modelled as perfect: Opentrons' simulator moves exactly
the volume the protocol asks for, so every well gets exactly 100 uL before the
reader adds its noise.

### The MuJoCo bench (milestone 4)

`benchpilot\sim\` builds a 3D physics model of the bench and makes the SO-101
arm carry the plate around it: **hotel -> OT-2 slot 1 -> reader -> hotel**.
It also runs on its own (below); since milestone 5 it is the orchestrator's arm.

What is on the bench (all sizes are simulation numbers; `layout.py` tags each
one with where it came from):

- **The arm**: MuJoCo Menagerie's SO-101 model, used unchanged
  (`sim/menagerie/robotstudio_so101/`, see `SOURCE.txt`). It stands on a 15 cm
  post, because this arm can only point its gripper straight down when the
  gripper is below about its own shoulder height.
- **The plate**: 127.76 x 85.48 mm, 14.22 mm tall, with its 96 wells placed
  from Opentrons' own definition of this Corning plate. The gripper opens to
  133 mm, so the plate is **not** scaled.
- **The OT-2**: an open-front box with the deck inside. All 12 deck slots are
  drawn from Opentrons' own deck definition; slot 1 (blue) has corner clips.
  The OT-2's gantry and pipette are just shapes; they don't move.
- **The hotel**: a short rack of shelves; the arm uses the top one.
- **The reader**: a hollow box with a slot at the front and a tray that
  slides out 16 cm to take the plate and back in to "read" it. Every part of it
  collides (see "Milestone 5 fixes").

How the arm knows where to go (**taught poses**). On a real robot a person
jogs the arm to each place and saves the joint angles. Here
`python -m benchpilot.sim teach` does that with a solver (inverse kinematics)
and saves the angles in `sim/taught_poses.yaml`. It also checks every path
between poses for collisions with the bench and with the arm itself.
Every turn between places happens with the arm **tucked** in close, which
keeps the arm and the plate clear of the OT-2's walls.

How the plate is carried (**friction grip**, since milestone 12). The jaws close
on the plate's short side until the gripper's force limit stops them, the code
checks the plate is really between them (the **grasp check**), and from then on
only friction between two finger pads and the plate holds it. Until milestone 11
a "weld" locked the plate to the gripper instead. See "The friction grip
(milestone 12)".

Where the plate is (**location**) is read from the physics, using the same
names as the orchestrator: `hotel`, `ot2_slot_1`, `reader_tray`, `gripper`,
`floor`. Slot 1's position comes from Opentrons' deck definition, and a test
checks that the OT-2 protocol loads the plate into slot 1, so the arm and the
OT-2 agree on where the plate is.

A headless run prints something like this (simulation numbers):

```
  placed at ot2_slot_1 : off by 0.69 mm (Opentrons deck x/y: +0.21, -0.65 mm), height -0.03 mm, turned +0.47 deg
  arm touched the bench: no
  jaws pressed into the plate when gripping (at most 0.5 mm is fine): hotel 0.36 mm, ot2_slot_1 0.33 mm, reader_tray 0.40 mm
  plate moved in the jaws while carried by friction (3 mm stops the arm): from hotel 0.32 mm, from ot2_slot_1 0.30 mm, from reader_tray 0.62 mm
  final plate location: hotel
  47.8 s simulated in 0.3 s of computer time
```

"Off by 0.69 mm" is the distance between the plate's centre and slot 1's
centre after the arm lets go, inside the physics model. It comes from the arm
sagging slightly under gravity, the plate settling into its clips and (since
milestone 12) the jaws pressing the plate against the fixed pad. It says
nothing about how accurate a real SO-101 would be (real ones are far less exact).

```bat
:: re-solve the poses after changing layout.py
python -m benchpilot.sim teach
:: also save pictures at each stop
python -m benchpilot.sim run --headless --snapshots runs\sim
:: save the whole model as one MJCF file
python -m benchpilot.sim xml runs\sim\bench.xml
```

### Try breaking it on purpose (milestone 2)

`--fault TARGET:KIND[:TIMES]` makes something go wrong on purpose. TARGET is
a step id (from the plan) or a machine name. You can give `--fault` several times.

```bat
:: the arm drops the plate on the way to the OT-2 -> FAILED (PLATE_DROPPED)
python -m benchpilot run plans\water_run.yaml --speed 5 --fault arm_hotel_to_ot2:drop_plate

:: the arm freezes mid-carry -> after the step's 20 s timeout: FAILED (TIMEOUT),
:: and the log shows the arm stopped while still holding the plate
python -m benchpilot run plans\water_run.yaml --speed 5 --fault arm_ot2_to_reader:hang

:: the OT-2's connection drops mid-protocol -> FAILED (DISCONNECTED)
:: (faults on the OT-2 need the stand-in OT-2: the real simulator can't be made to fail on demand)
python -m benchpilot run plans\water_run.yaml --speed 5 --ot2 fake --fault ot2_run_protocol:disconnect

:: the reader glitches twice; a read is safe to repeat, so it retries and the run still ends DONE
python -m benchpilot run plans\water_run.yaml --speed 5 --fault reader_read:transient:2

:: the same glitch on an arm move is NOT retried -> FAILED (DRIVER_ERROR)
python -m benchpilot run plans\water_run.yaml --speed 5 --fault arm_hotel_to_ot2:transient

:: chaos test: 300 runs with random faults, then a table of how each one ended
python -m benchpilot chaos plans\water_run.yaml --runs 300

:: the same rules checked against the MuJoCo arm (slower: about 1 s per run, more with hangs)
python -m benchpilot chaos plans\water_run.yaml --runs 30 --arm mujoco
```

| Fault kind | Target | What happens |
|---|---|---|
| `hang` | step | the machine stops answering; only `abort()` frees it (the arm freezes mid-carry, holding the plate) |
| `error` | step | the machine reports a failure that retrying won't fix |
| `transient` | step | the machine reports "glitch, try again" |
| `drop_plate` | `move_plate` step | the plate falls halfway through the move |
| `disconnect` | step | the connection is lost halfway through |
| `connect_fail` | machine | `connect()` fails during preflight |
| `status_glitch` | machine | `status()` says BUSY a few times before IDLE |
| `abort_hang` | machine | `abort()` itself gets stuck |

Press `Ctrl+C` during a run to see an `OPERATOR_ABORT` safe stop.

If the environment ever needs rebuilding:
`py -3.11 -m venv .venv` then `.venv\Scripts\python.exe -m pip install -r requirements.txt`.

## Key ideas

**Driver contract.** Every machine is controlled through the same four
methods, defined in `benchpilot/drivers/base.py`:

- `connect()`: get ready; raise an error if impossible.
- `status()`: report the state right now (`IDLE`, `BUSY`, `ERROR`, ...). Must answer instantly.
- `execute(cmd, timeout)`: do one action, like `move_plate`, and return a result (`ok` true/false plus data).
- `abort()`: stop moving now. Safe to call any time.

Because the orchestrator only knows these four methods, swapping a fake arm
for a simulated arm later does not change the orchestrator at all.

There is also one *optional* extra, `validate(cmd)`: a dry-run check that
preflight calls for every step before anything moves. Drivers that can't check
anything in advance just say "fine". The OT-2 driver uses it to simulate the
protocol, which is how a misspelled labware name is caught in preflight.

**State machine.** A run is always in exactly one state, and only these moves are allowed:

```
IDLE -> PREFLIGHT -> RUNNING -> DONE
           |            |
           +------------+--> SAFE_STOP -> FAILED
```

- `PREFLIGHT`: before anything moves, check that every machine the plan needs exists,
  connects, says it is ready, knows every action the plan will ask of it, and
  passes each machine's own dry-run check of its steps (e.g. the protocol simulates).
- `RUNNING`: execute steps 2 to 7 in order.
- `SAFE_STOP`: something went wrong. Send `abort()` to **every** machine, not just the
  one that failed, because a lab cell is only safe when everything has stopped.
- `FAILED` always records a **failure category**:

  | Category | Meaning |
  |---|---|
  | `PREFLIGHT_FAILED` | a problem found before anything moved: a machine missing, not connecting, not ready, already holding a plate, a plan asking for something not allowed, or a protocol the OT-2 simulator rejects |
  | `TIMEOUT` | a step took longer than its `timeout_s` |
  | `PLATE_DROPPED` | the arm lost the plate |
  | `DISCONNECTED` | contact with a machine was lost mid-run |
  | `DRIVER_ERROR` | a machine reported a failure, and retrying was not allowed or did not help |
  | `DRIVER_EXCEPTION` | the driver's own code crashed (a bug) |
  | `OPERATOR_ABORT` | a person pressed Ctrl+C |

**A run never hangs.** Each driver call runs in a helper thread. The
orchestrator waits at most the step's `timeout_s`; if no answer comes, it
stops waiting and safe-stops. Even `abort()` calls have a 5 s limit, so a
machine whose stop button is itself stuck can't freeze the run either.

**Retry only what is safe to repeat.** Some failures are "try again"
glitches. Retrying is tempting, but repeating a half-finished arm move could
crash the arm into something or drop the plate. So a failed step is retried
only when **all** of these hold:

1. the machine says the failure is a "try again" kind (`retryable`),
2. the action is on that machine's list of **retry-safe actions**: things that
   move no plate and give the same answer if repeated. Today that is only the
   reader's `read`. Checking a machine's `status()` is also always safe, so
   preflight re-checks a machine that says BUSY,
3. the step allows retries (`retries:` in the plan; the plan is rejected in
   preflight if it puts `retries` on any other kind of step),
4. the machine reports it is **not holding a plate** right now.

Otherwise the run safe-stops.

**After a safe stop** the log records each machine's state (`status_after_abort`),
including whether the arm is still holding the plate. That's what a person
would need to know before walking up to the bench.

**Chaos testing.** `tests/test_chaos.py` runs the plan 400 times with random
faults, in compressed time (instant actions, 0.25 s timeouts, about 10 s in total). For every
run it checks: the run ended DONE, or FAILED with a category; the outcome
is the one the safety rules predict; the run finished within its worst-case
time limit; no move or other non-retry-safe step ran twice; and a DONE run
left the plate back in the hotel. The rules are written out a second time,
separately, in `predict_outcome()` in `faults.py`, so a bug in the orchestrator
shows up as a mismatch instead of being copied into the check.

**Run log.** Each run writes `runs/<run_id>.jsonl`: one JSON object per
line, one line per event. Every line has `ts` (UTC time), `run_id`,
`step_id`, `event`, `duration_s` and `state`. Events include `run_started`,
`state_changed`, `step_started`, `machine_ready`, `status_retry`, `step_ok`,
`step_retry`, `retry_refused`, `step_failed`, `step_timeout`, `abort_sent`,
`abort_timeout`, `abort_error`, `status_after_abort`, `step_checked` (a
preflight dry-run result), `qc_result`, `run_done` and `run_failed`. The OT-2
step's `step_ok` line holds the volume of every well; the reader's holds every
absorbance, estimated volume, and the pass/fail verdict. (The console shortens
those 96-value tables to `<96 values>`; the file keeps them all.) JSON-lines is easy
to read by eye and easy to load later (`pandas.read_json(path, lines=True)`).

## Every file, explained

```
benchpilot/
  README.md                  this file
  requirements.txt           the Python packages to install (and why opentrons is pinned)
  requirements-llm.txt       optional: LangChain + Gemini's package, for the plan assistant's real model
  .env.example               the settings template: copy to .env and paste your API key (see "The plan
                             assistant"). .env itself is git-ignored and never committed
  pyproject.toml             project name, allowed Python versions, and pytest settings
  .gitignore                 tells git to skip the venv, caches and run logs
  .vscode/settings.json      tells VS Code to use .venv's Python and to find the tests
  .venv/                     the virtual environment: a private copy of Python 3.11 + packages
                             for this project only. Never edit; never commit.

  .github/workflows/ci.yml   milestone 11: the CI (core, dashboard and ROS 2 jobs) on every push

  plans/
    water_spin_run.yaml      milestone 11: the water run with a centrifuge spin before the read
    water_run.yaml           the 7-step plan. Each step: id, machine, action, params, timeout_s,
                             optional retries / retry_delay_s, description. Edit this to change
                             what the workcell does.

  benchpilot/                the Python package (the actual program)
    __init__.py              marks the folder as a package; holds the version number
    __main__.py              the command line. `run <plan>` runs once (options: --fault, --protocol,
                             --ot2 sim|fake, --speed); `chaos <plan>` runs many times with random
                             faults (always with the fast stand-in machines) and prints a table;
                             `batch <plan>` and `report [folder]` are milestone 6.
                             Exit code 0 = DONE (and QC passed) / all chaos runs fine, 1 = FAILED,
                             2 = bad input, 3 = DONE but the plate failed its volume check.
    plan.py                  reads the YAML file and checks it with pydantic: every step has an
                             id/machine/action/positive timeout, ids are unique, step 1 is the
                             preflight. A bad plan is rejected before anything runs.
    orchestrator.py          the heart: the state machine, preflight checks, running each step
                             with a timeout, the safe-retry rules, and safe stop. Start reading here.
    faults.py                the failure categories; the fault kinds and FaultInjector that make
                             fake machines misbehave on purpose; random_faults() for chaos runs;
                             predict_outcome(), the independent statement of the safety rules
    chaos.py                 runs a plan hundreds of times with random faults and checks each run
                             against the rules (used by `benchpilot chaos` and by the chaos test)
    batch.py                 milestone 6: runs a plan many times with a fixed, chosen fault menu
                             (the seed only shuffles the order) and records each run's faults in its log
    report.py                milestone 6: reads every run log in a folder; prints the success rate
                             (Wilson 95% interval), failures by category, step durations and any
                             logs it couldn't use; draws the chart titled "simulated"
    envfile.py               reads .env (NAME=value lines) into the environment at startup;
                             your real environment wins; reports names, never values
    runlog.py                writes the runs/<run_id>.jsonl file, and prints the one-line-per-event
                             console output you see while a run is going
    api/                     milestone 8: the REST API
      runner.py              RunManager: one run at a time in a background thread, abort, history;
                             PlainBackend builds the machines in this process (the ROS backend is in ros2/)
      live.py                RunView: the live picture of a run (state, steps, machines, failure
                             category), built only from its log lines, so an old run's log rebuilds it
      app.py                 the FastAPI routes and the WebSocket that pushes every change
      serve.py               `python -m benchpilot serve` (also serves the dashboard)
      assistant_routes.py    milestone 10: the plan assistant's routes; keeps drafts in memory and
                             saves an approved one's two files (never overwrites, never starts a run)
    assistant/               milestone 10: the plan assistant
      catalog.py             the labware and pipettes a draft may use, with well sizes and volumes
      draft.py               the draft's shape (pydantic), the checker (labware, slots, wells,
                             volumes, tips, reader noise), and the plan and protocol it would save
      model.py               the LangChain part: the instructions, structured output into the
                             draft's shape, and BENCHPILOT_LLM (provider:model) to pick a model
    drivers/
      template.py            milestone 11: copy this to add a machine (a working plate sealer
                             example, with the steps to follow)
      centrifuge.py          milestone 11: the mock centrifuge (lid, spin, balance, coasting rotor)
      mujoco_reader.py       the reader with its tray in the physics bench: the tray slides the plate
                             in for the read and back out (the measurement stays the mock's)
      mujoco_centrifuge.py   the centrifuge in the physics bench: the mock's rules, with the rotor
                             and lid driven in MuJoCo (the liquid is not simulated)
      __init__.py            exports the driver classes. `make_drivers()` builds the machines for a
                             normal run (simulator-backed OT-2, MuJoCo arm, mock reader);
                             `make_fake_drivers()` builds all-fake machines for fast tests
      ot2_sim.py             SimOT2, the OT-2 driver: runs the protocol through Opentrons' simulator
                             (dry run in preflight, real run in the step), turns the simulator's log
                             into volume per well, and stores it on the plate. abort() kills the
                             simulation. volumes_from_moves() is the log-to-volumes arithmetic.
      ot2_sim_worker.py      a small script SimOT2 starts as a separate process: it calls
                             opentrons.simulate on one protocol file and prints the liquid moves,
                             labware and log as JSON (separate process = can be killed on abort)
      base.py                the driver contract: Command, Result (with error_code and retryable),
                             DriverStatus (with holding_plate) and the abstract Driver class with
                             connect/status/execute/abort and its list of retry-safe actions
      fake.py                FakeArm, FakeOT2, FakePlateReader. Each action waits a fixed time,
                             updates the shared bench, and returns OK, unless a fault says otherwise.
                             They also count how often each step ran, so tests can prove that a
                             move never ran twice. measure_plate() is the mock reader's physics:
                             volume -> liquid height -> absorbance + noise -> estimated volume -> pass/fail.
                             FakeOT2 is the instant stand-in (puts 100 uL in every well, ignores
                             the protocol file).
      mujoco_arm.py          milestone 5: MujocoArm, the arm driver backed by the MuJoCo bench. Same
                             four calls as every machine. Checks the plate location agrees with the
                             physics, takes the zone lock for moves near the OT-2, turns faults into
                             physics (drop, freeze), and tints the plate's wells by volume.
      world.py               FakeWorld: the shared bench. Where the plate is (hotel, ot2_slot_1,
                             reader_tray, gripper, floor), whether the reader tray is open, and the
                             plate itself (PlateState): its labware name, well size, and the volume
                             in each well. The drivers check it, e.g. the arm refuses to move a
                             plate that isn't where the step says it is. Also the ZoneLock the arm
                             and the OT-2 share (milestone 5).
    sim/                     milestone 4: the MuJoCo bench
      __main__.py            the command line: teach, run --headless [--snapshots DIR] [--clearance], view, xml
      layout.py              every bench measurement in one place, each tagged [opentrons] (from
                             Opentrons' definitions), [plan] (from the plan), [approx] (rough real-life
                             size) or [layout] (our choice). Reads slot positions from Opentrons' deck
                             definition and well positions from its plate definition.
      scene.py               builds the 3D model: loads the Menagerie arm unchanged, adds the post,
                             OT-2, deck slots, clips, hotel, reader with sliding tray, and the plate
      kinematics.py          the pose solver ("teaching"): finds joint angles that put the gripper
                             where it should be, pointing down with the jaws across the plate's short
                             side, and checks every path between poses for collisions
      bench.py               runs the physics: smooth moves between taught poses, grasp check,
                             friction carry with a slip check every step, the reader tray, reading the plate's location from the physics,
                             measuring placement error, and watching for collisions
      clearance.py           measures how deeply two parts overlap from their shapes, even parts that
                             are not allowed to collide (the overlap tests and run --clearance use it)
      png.py                 saves a rendered picture as a PNG file (no extra packages needed)
      view3d.py              what the dashboard's 3D view gets: the bench's shapes once, then the
                             moving parts' positions (and the rotor's speed) as the run goes

  tests/
    conftest.py              shared test helpers: loads the plan, makes a fast-timeout copy, reads logs
    test_orchestrator.py     the normal path: a run reaches DONE, logs all 7 steps, and returns the
                             plate to the hotel; preflight catches a missing or unconnectable
                             machine; a crashing driver is caught; illegal state moves are refused
    test_faults.py           one test per fault: hang -> TIMEOUT (arm frozen holding the plate),
                             dropped plate, disconnect, errors; a read glitch is retried and the run
                             finishes; arm moves and protocol runs are never retried; nothing is
                             retried while holding a plate; a stuck abort can't freeze the safe stop
    test_chaos.py            400 runs with random faults; every one must end as the rules predict
    test_ot2_protocol.py     milestone 3: the good protocol passes QC with exactly 100 uL in all 96
                             wells; the misspelled one fails preflight with nothing moved; the 80 uL
                             one finishes but fails QC; abort kills a running simulation; the
                             log-to-volume arithmetic and the reader's physics are right
    test_sim_bench.py        milestone 4: the cycle visits hotel -> slot 1 -> reader -> hotel; slot-1
                             error under 1 mm; no collisions; names, slot and plate size agree with the
                             orchestrator and Opentrons; taught poses still fit the layout; the grasp
                             check refuses an empty nest; a dropped plate reads as "floor"; nudging
                             the plate +1 mm along a deck axis reports +1 mm on that axis.
                             Milestone 5 fixes: the jaws touch the plate but go in at most 0.5 mm;
                             no arm part goes into any bench part over a cycle; every solid part
                             collides; the reader is clear of the arm; the jaws can't pass through
    test_report.py           milestone 6: the report on hand-made logs with known answers: counts,
                             rate and interval, categories (including unknown ones), step medians and
                             spread, every kind of bad log, the chart's title; the batch's exact mix
    test_api.py              milestone 8: the routes (start, 409 on a second start, status, abort,
                             bad requests, history, a fault's category, the WebSocket), the
                             orchestrator's abort (mid-step, in preflight, before start), and an
                             abort while the MuJoCo arm is mid-swing
    test_dashboard.py        milestone 9: the API serves the built dashboard; the dashboard's
                             recorded test messages still match what the API sends
    test_driver_contract.py  milestone 11: the rules every driver follows, run on all six drivers
    test_centrifuge.py       milestone 11: the centrifuge's own rules, the spin plan DONE, chaos on it
    test_centrifuge_setup.py   both benches: the plan picks one, nothing overlaps, every path is
                             clear, the cycle through the centrifuge, rotor speed and index, the
                             spin plan DONE, the lid won't close on the arm, an abort mid-spin
    test_view3d.py           the 3D view's scene and frames, the routes, recording and replay
    test_reader_tray.py      the plate rides into the reader on its tray for the read (both benches);
                             the tray starts closed, won't close on the arm, stays out on a hung read,
                             and stops where it is on an abort
    test_friction_grip.py    milestone 12: no weld left; only the pads touch the held plate and friction
                             carries its weight; the approach beside the plate is clear; friction 0.15
                             still holds; friction 0.03 slips on the lift and the arm stops; friction
                             lost mid-carry is caught at once; the slippery plan run ends in a safe stop
    test_assistant.py        milestone 10 (with a fake model): the 500 uL draft is rejected with a
                             clear error; approving only saves; the pasted text stays data; every
                             check of the validator; the catalog matches Opentrons; an approved
                             plan runs DONE with Opentrons' simulator (run by the test, not the assistant)
    test_envfile.py          the .env file: loaded, your environment wins, a missing file is fine,
                             the key never reaches the console, .env stays git-ignored
    test_mujoco_arm.py       milestone 5: the whole plan runs DONE on the MuJoCo arm with both sims
                             agreeing on the plate; each fault as physics; the zone lock (arm and
                             OT-2 can't both hold it, every move takes it, the monitor catches a
                             breach); grasp check; location disagreement; abort; well tint; chaos
    protocols/
      water_transfer_typo.py     broken on purpose: labware name misspelled ("..._flatt")
      water_transfer_80ul.py     wrong on purpose: 80 uL instead of 100 uL

  scripts/
    check_setup.py           Milestone 0 check: prints versions, drops a simulated ball in MuJoCo
                             to prove physics works, and runs `opentrons_simulate --help`
    check_report_tests.py    milestone 6: plants 8 bugs in report.py one at a time (in a temporary
                             copy) and checks that tests/test_report.py catches every one
    record_dashboard_fixtures.py   milestone 9: records what the API pushes during two runs, and two
                             answers of the plan checker, for the dashboard's tests (dashboard/tests/fixtures/)

  dashboard/                 milestone 9: the web page (React + TypeScript, built with Vite); dist/
                             is the built page the API serves. Its own README.md explains every file.

  docs/
    milestone6_report_example.png   the chart from a 45-run simulated batch (faults injected by us)

  ros2/                      milestone 7: the ROS 2 packages (interfaces, the C++ zone lock, the
                             workcell and scheduler nodes, the launch file and its tests), the
                             setup script and env.sh. Its own README.md explains every file.
  tests/test_ros_hooks.py    milestone 7: the two hooks ROS needs in the core code (run-log listener,
                             the OT-2 simulator's own Python); no ROS needed

  runs/                      one .jsonl log per run appears here (.gitkeep keeps the empty folder)
  protocols/
    water_transfer.py        the OT-2 protocol: plate on slot 1, tips on slot 2, water reservoir on
                             slot 3, single-channel 300 uL pipette; 100 uL into all 96 wells
  sim/
    taught_poses.yaml        the arm's saved joint angles for each place (made by `teach`; don't edit)
    taught_poses_centrifuge.yaml   the same for the bench with the centrifuge (`teach --setup centrifuge`)
    menagerie/robotstudio_so101/
                             the SO-101 arm model from MuJoCo Menagerie, unchanged (Apache 2.0
                             licence; SOURCE.txt says where and which version it came from)
```

## Notes

- `opentrons` is pinned to **8.8.2**, the newest release that still simulates
  OT-2 protocols. 9.x refuses them ("designed for an OT-2 robot ... download
  the Opentrons-OT2 app"), and 10.x also crashes on import under Python 3.10/3.11.
- Opentrons keeps its settings in `C:\Users\<you>\.opentrons`. The simulator
  prints "robot_settings.json not found. Loading defaults" there on first use; that is normal.
- Every number in this project is a simulation number. The absorbance values
  come from a made-up dye strength and noise level applied to the simulator's
  volumes; nothing is measured. All timings are simulated or the fakes' made-up durations.
  The pipetted volumes are exact because the simulator models a perfect pipette;
  a real OT-2 is typically within a few percent. The bench's sizes, masses, motor
  settings, placement errors and times all come from the MuJoCo model.
- The run report's success rate comes from faults we chose and injected, so it
  is not a failure rate of anything real. See "The run report (milestone 6)".
- Over ROS 2 (milestone 7) the core code runs on Python 3.14 too (the whole test suite passes
  there), but Opentrons 8.8.2's simulator does not, so it gets its own Python 3.11. The
  Windows setup stays on Python 3.11 (`requires-python` in pyproject.toml is unchanged).
- `--fail-at` and `--hang-at` from milestone 1 are replaced by
  `--fault STEP:error` and `--fault STEP:hang`.
