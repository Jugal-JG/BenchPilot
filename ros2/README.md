# BenchPilot on ROS 2 (milestone 7)

The same simulated bench, run over ROS 2 Lyrical Luth instead of plain Python calls.
Nothing about the simulation changed: the MuJoCo arm, Opentrons' simulator, the mock
reader, the orchestrator's state machine, retries and safe stop are the same code.
What changed is how the pieces talk to each other.

**Every number in this project is a simulation number.** There is no hardware.

## What ROS 2 does here

```
 benchpilot_scheduler (Python)          workcell (Python)                    zone_lock_server (C++)
 -----------------------------          -----------------                    ----------------------
 the unchanged Orchestrator,            all three machine drivers on         owns the OT-2 zone:
 with a RosDriver per machine   --->    one shared simulated bench           one holder at a time,
                                        /benchpilot/<m>/execute  (action)    a second one is refused
   execute  = action goal                /benchpilot/<m>/connect  (service)
   abort    = abort service, then        /benchpilot/<m>/status   (service)  /benchpilot/zone_lock  (service)
              cancel the goal            /benchpilot/<m>/abort    (service)  /benchpilot/zone_state (latched topic)
   status   = service, 2 s limit         /benchpilot/<m>/validate (service)        ^
                                         /benchpilot/workcell/summary              |
 publishes                                         |                               |
   /benchpilot/run_events (every log line)         +--- arm and OT-2 take/give ----+
   /benchpilot/run_state  (latched)                     back the zone here
   /benchpilot/faults     (latched)
```

`<m>` is `arm`, `ot2` or `reader`. Message types are in `benchpilot_interfaces`.

- **Arm moves (and every other step) are a ROS 2 action** (`MachineCommand`): the goal is the
  step, feedback comes about 5 times a second (state, holding the plate or not, seconds
  elapsed), and when a step times out the scheduler cancels the goal.
- **The OT-2 zone lock is a service** in its own C++ node. The arm asks for the zone
  before reaching into the OT-2; the OT-2 asks before it runs a protocol. If the
  service can't be reached, the answer is "no", so the arm never goes in without the lock.
- **Run states and faults are topics.** Anything can listen: `ros2 topic echo /benchpilot/run_state`.
- **The scheduler is an rclpy action client** running the same orchestrator as `python -m benchpilot run`.

The workcell node serves every machine `make_drivers()` builds, each with its own
action and services under `/benchpilot/<machine>/`: arm, ot2, reader, and since
milestone 11 the mock centrifuge (`plans/water_spin_run.yaml`, with the stand-in arm).
A new machine made from `benchpilot/drivers/template.py` appears here with no change
to the ROS code.

Why the machines share one node: they stand on one simulated bench (where the
plate is, whether the reader tray is open, how much liquid is in each well). Splitting
them into separate processes would mean rewriting that shared state, which this
milestone does not touch. Why the C++ node is the zone lock and not the arm: the arm's
physics is Python MuJoCo, so a C++ arm node would only pass calls through to Python.
The zone lock is a small piece of logic both machines depend on, and it stands alone.

## Opentrons and Python 3.14: the bridge

ROS 2 Lyrical on Ubuntu 26.04 uses the system Python, **3.14** (checked in the official
`ros:lyrical-ros-base-resolute` image: Python 3.14.4). `rclpy` only works with that Python.

| Package | On Python 3.14 | Evidence |
|---|---|---|
| mujoco | works | the whole MuJoCo test set passes on 3.14; the water run gives the same placement errors (0.26 / 0.34 / 0.31 mm, simulated) as on 3.11 |
| opentrons 8.8.2 | **fails** | `opentrons.simulate` crashes: it calls `asyncio.get_child_watcher`, which Python 3.14 removed |

So the OT-2 simulator runs through a bridge. BenchPilot already ran it as a separate
process (`ot2_sim_worker.py`, which prints JSON). That process now uses its own
Python 3.11, set with `BENCHPILOT_OT2_PYTHON` (or the launch argument `ot2_python:=`).
Everything else, ROS included, runs natively on 3.14. On Windows nothing changes:
`BENCHPILOT_OT2_PYTHON` is unset, so the simulator uses the venv's own Python as before.

Two Python environments, both made by `ros2/setup_venvs.sh`:

- `.venv-ros`: the system Python 3.14 (it can see `rclpy`) plus mujoco, pydantic,
  pyyaml, matplotlib, pytest and `opentrons-shared-data` (layout reads Opentrons' deck data).
- `.venv-ot2`: Python 3.11 (downloaded by `uv`) with `opentrons==8.8.2`, used only by the OT-2 simulator.

## Install ROS 2 Lyrical on your Ubuntu 26.04 (WSL)

These are the official steps from the ROS 2 Lyrical docs ("Installing on Ubuntu",
deb packages; Ubuntu 26.04 "Resolute Raccoon" is Lyrical's Tier 1 Ubuntu), with
`ros-base` (no GUI tools) because BenchPilot needs no RViz.

From Command Prompt, open your Ubuntu:

```bat
wsl -d Ubuntu
```

Everything below runs inside Ubuntu.

```bash
# 1. a UTF-8 locale
locale  # check for UTF-8
sudo apt update && sudo apt install locales
sudo locale-gen en_US en_US.UTF-8
sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
export LANG=en_US.UTF-8

# 2. the Universe repository
sudo apt install software-properties-common
sudo add-apt-repository universe

# 3. the ROS 2 apt source (keys and repository settings, as a package)
sudo apt update && sudo apt install curl -y
export ROS_APT_SOURCE_VERSION=$(curl -fsSL -o /dev/null -w '%{url_effective}' https://github.com/ros-infrastructure/ros-apt-source/releases/latest | awk -F/ '{print $NF}')
curl -L -o /tmp/ros2-apt-source.deb "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.$(. /etc/os-release && echo ${UBUNTU_CODENAME:-${VERSION_CODENAME}})_all.deb"
sudo dpkg -i /tmp/ros2-apt-source.deb

# 4. ROS 2 Lyrical (ros-base) and the build tools (colcon, rosdep, compilers)
sudo apt update
sudo apt upgrade
sudo apt install ros-lyrical-ros-base ros-dev-tools

# 5. rosdep (finds system packages a ROS package needs)
sudo rosdep init
rosdep update

# 6. what BenchPilot's setup script needs
sudo apt install python3-venv python3-pip git

# check: should print "lyrical"
source /opt/ros/lyrical/setup.bash && echo $ROS_DISTRO
```

## Get BenchPilot and build it

Clone inside Ubuntu's own disk (`~/`), not under `/mnt/c/`: builds there are much slower.

```bash
cd ~
git clone https://github.com/Jugal-JG/BenchPilot.git benchpilot
cd benchpilot
git checkout claude/project-thread-xf5esf      # milestones 7 to 12, until merged into main

bash ros2/setup_venvs.sh                       # the two Python environments (about a minute)
source ros2/env.sh                             # ROS 2 + .venv-ros + BENCHPILOT_OT2_PYTHON
rosdep install --from-paths ros2/src --ignore-src -y   # test tools (pytest, launch_testing)
cd ros2 && colcon build && cd ..
source ros2/env.sh                             # again, now that ros2/install exists
```

In every new terminal: `cd ~/benchpilot && source ros2/env.sh`.

## Run it

```bash
# the whole plan, all three nodes started by the launch file (about 10 s of computer time)
ros2 launch benchpilot_ros workcell.launch.py plan:=$PWD/plans/water_run.yaml

# a fault: the arm drops the plate on its second move -> FAILED, PLATE_DROPPED
ros2 launch benchpilot_ros workcell.launch.py plan:=$PWD/plans/water_run.yaml faults:=arm_ot2_to_reader:drop_plate

# a hang: the arm freezes on its second move; with 20 s step timeouts the goal is cancelled -> TIMEOUT
ros2 launch benchpilot_ros workcell.launch.py plan:=$PWD/plans/water_run.yaml ot2:=fake faults:=arm_ot2_to_reader:hang
```

Launch arguments: `plan` (full path, required), `arm` (`mujoco`|`fake`), `ot2` (`sim`|`fake`),
`faults` (`STEP:KIND[,...]`, the same as `--fault`), `runs_dir`, `ot2_python`, `speed`
(fake machines only), `quiet`, `step_timeout` (seconds, replaces every step's timeout),
`abort_timeout`, `run_scheduler` (`false` starts only the zone lock and the workcell),
`wait_listeners` (default 0: the run waits until that many listeners on
`/benchpilot/run_events` are found, so they get every line; the topic is not latched, so a
listener found only after the run started misses its first lines). At the end the scheduler
waits until every listener has acknowledged every event before it closes.

The end of a run looks like the non-ROS run, plus one line about ROS 2:

```
RESULT: DONE in 9.41 s of computer time (over ROS 2)
QC:     PASS  (reader_read) 96 wells, expected 100 uL +/- 5%, measured mean 100.1 uL (min 98.3, max 102.0, CV 0.69%), 0 wells out of tolerance
ARM:          hotel -> ot2_slot_1  off by 0.69 mm (Opentrons deck x/y: +0.21, -0.65 mm), 16.0 s simulated
ARM:     ot2_slot_1 -> reader_tray off by 0.70 mm (bench x/y: -0.41, +0.56 mm), 13.9 s simulated
ARM:    reader_tray -> hotel       off by 0.66 mm (bench x/y: +0.12, -0.65 mm), 14.0 s simulated
ZONE:   arm inside the OT-2's space for 16.7 s simulated, 0 physics steps of that without the zone lock (lock held by the C++ zone_lock_server: 8 service calls, 0 refused)
PLATE:  hotel (orchestrator), hotel (MuJoCo physics)
LOG:    runs/20261206-....jsonl
ROS 2:  6 action goals sent, 0 cancelled, 24 run events published
```

When a run FAILS (a fault you injected), the launch output also says
`[ERROR] [scheduler-3]: process has died ... exit code 1`. That is expected: the
scheduler exits with 1 for a failed run (as `python -m benchpilot run` does), and
the launch file then shuts the other two nodes down.

Watching from another terminal (`source ros2/env.sh` first):

```bash
ros2 launch benchpilot_ros workcell.launch.py plan:=$PWD/plans/water_run.yaml run_scheduler:=false   # nodes only
ros2 node list
ros2 service call /benchpilot/zone_lock benchpilot_interfaces/srv/ZoneLock "{zone: ot2_zone, owner: me, op: 1}"
ros2 topic echo /benchpilot/zone_state
ros2 action send_goal --feedback /benchpilot/arm/execute benchpilot_interfaces/action/MachineCommand \
  "{step_id: try, action: move_plate, params_json: '{\"source\": \"hotel\", \"destination\": \"ot2_slot_1\"}', timeout_s: 60}"
ros2 run benchpilot_ros scheduler plans/water_run.yaml       # then run the plan against those nodes
ros2 topic echo /benchpilot/run_state
```

(Run the `send_goal` line only after `connect`: `ros2 service call /benchpilot/arm/connect benchpilot_interfaces/srv/Trigger`.
Give the zone back before the scheduler runs: the same `ZoneLock` call with `op: 2`.)

## The REST API over ROS 2 (milestone 8)

One command starts the C++ zone lock, the workcell node and the API node:

```bash
ros2 launch benchpilot_ros api.launch.py          # Ctrl+C stops all three
```

Then open http://localhost:8000/docs in a browser (on Windows too: WSL2 passes
`localhost` through). The routes, one run at a time, and the curl examples are the
same as `python -m benchpilot serve`; see the main README's "The REST API (milestone 8)".
`curl http://127.0.0.1:8000/api/health` answers `"mode": "ros"` here.

Each run is a run of the orchestrator inside the API node, with RosDrivers for the
machines, exactly like the scheduler. Before each run the API asks the workcell for a
fresh bench with the run's options (service `/benchpilot/workcell/configure`: arm, OT-2,
faults), so faults are picked per run in the request, not in the launch command. Every
log line also goes out on `/benchpilot/run_events`, `/benchpilot/run_state` and
`/benchpilot/faults`, as with the scheduler.

Launch arguments: `port` (8000), `host` (`127.0.0.1`; use `0.0.0.0` only if your browser on
Windows can't reach `localhost`), `runs_dir`, `ot2_python`.

If a machine was told to freeze even on abort (the `abort_hang` fault), the workcell
can still be busy with it afterwards, and the next start says the workcell refused the
new run. Stop the launch with Ctrl+C and start it again.

## Tests

```bash
source ros2/env.sh
python -m pytest -q                       # the core tests (no ROS needed), now on Python 3.14
cd ros2 && python -m colcon test --event-handlers console_direct+ && python -m colcon test-result --verbose
```

Use `python -m colcon` so the tests run with `.venv-ros`'s Python, which has mujoco
and pydantic. (After `source ros2/env.sh`, plain `colcon` does the same: env.sh makes it
run `python -m colcon`. Before, plain `colcon` ran the tests on `/usr/bin/python3` and two
test files failed with "No module named 'pydantic'".) What `colcon test` runs:

- `test_zone_table` (C++, gtest): the zone lock's rules.
- `test_zone_lock_server.py` (launch_testing): starts the C++ server; the Python client the
  workcell uses gets the zone, is refused when the other machine holds it, gives it back,
  and a late listener learns the holder from the latched topic.
- `test_workcell_runs.py`: real `ros2 launch` runs: the water run reaches DONE with
  Opentrons' simulator through the bridge; `drop_plate` ends PLATE_DROPPED; every fault
  scenario of the run report's batch menu ends the way `predict_outcome` (the safety rules)
  says; a listener on `/benchpilot/run_events` receives every log line, in order.
- `test_api_ros.py` (milestone 8): starts `api.launch.py` and talks to it over HTTP, as curl
  would: the plans are listed; a `drop_plate` fault ends PLATE_DROPPED; a hang is aborted
  in seconds (not after its 60 s timeout), a second start meanwhile gets 409, and the next
  run reaches DONE on a fresh bench; the water run reaches DONE with Opentrons' simulator.

Without ROS (Windows), these files are skipped and `python -m pytest` runs the core tests only.

## Files

```
ros2/
  README.md                       this file
  requirements-ros.txt            what .venv-ros adds to the system Python
  setup_venvs.sh                  makes .venv-ros and .venv-ot2
  env.sh                          source it in every terminal
  src/
    benchpilot_interfaces/        the message types (CMake, generated for C++ and Python)
      action/MachineCommand.action   one step: goal, feedback, result
      srv/Trigger.srv                connect / status / abort / info / summary
      srv/Validate.srv               preflight dry run of one step
      srv/ZoneLock.srv               QUERY / ACQUIRE / RELEASE a zone
      srv/Configure.srv              a fresh bench with new options (the API, milestone 8)
      msg/ZoneState.msg              who holds the zone (latched topic)
      msg/RunEvent.msg               one run-log line
    benchpilot_zone_lock/         C++ (rclcpp)
      include/.../zone_table.hpp     the lock's rules, no ROS in it (unit tested)
      src/zone_lock_server.cpp       the node: service + latched topic
      test/test_zone_table.cpp       gtest
    benchpilot_ros/               Python (rclpy)
      benchpilot_ros/workcell_node.py   the three drivers as actions and services
      benchpilot_ros/ros_zone.py        the zone lock client the drivers use (fail-safe)
      benchpilot_ros/ros_driver.py      a Driver whose machine is over ROS 2
      benchpilot_ros/scheduler_node.py  the orchestrator over ROS 2, publishes the topics
      benchpilot_ros/api_node.py        the REST API (milestone 8) with the machines over ROS 2
      benchpilot_ros/_spin.py           small helpers (background spinning, latched QoS)
      launch/workcell.launch.py         starts all three nodes
      launch/api.launch.py              zone lock + workcell + the REST API
      test/                             the launch tests above
```
