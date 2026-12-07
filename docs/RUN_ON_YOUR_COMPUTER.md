# Running milestones 8 to 12 on your own computer

Nothing here is hosted: everything runs on your laptop, and the API listens on
`127.0.0.1` only. Every number BenchPilot prints is a simulation number.

The new code is on the branch `claude/project-thread-xf5esf` of
https://github.com/Jugal-JG/BenchPilot.

There are two ways to run it. Pick one, or do both:

- **A. Ubuntu in WSL** (the main way): plain Python and ROS 2, in the folder
  `~/benchpilot` you set up for milestone 7.
- **B. Windows, plain mode** (Command Prompt, no ROS): in
  `C:\Users\jugal\Desktop\Projects\Robots\benchpilot`, with its `.venv`.

## What gets installed

Only Python packages, and only into BenchPilot's own virtual environments
(`.venv-ros` in Ubuntu, `.venv` on Windows). Nothing system-wide, no `sudo`.

| Package | Version | Why |
|---|---|---|
| fastapi | 0.165.2 | the REST API (milestone 8) |
| uvicorn[standard] | 0.55.0 | the web server the API runs in (pulls in websockets, httptools, uvloop on Ubuntu, watchfiles, python-dotenv) |
| httpx2 | 2.18.0 | only for the API tests |
| langchain-core | 1.8.5 | the plan assistant (milestone 10) (pulls in langsmith, jsonpatch, tenacity, and a few small helpers) |

Not needed, only if you want them later:

- **A real model for the plan assistant**: `langchain` plus one provider package
  (for example `langchain-anthropic`) and that provider's API key. Without it the
  assistant is off and everything else works. See the README's "The plan assistant".
- **Node.js packages** (React, Vite, TypeScript; about 60 MB in `dashboard/node_modules`):
  only to change the dashboard page. The built page is already in the repository,
  so running the dashboard needs no Node.js. Your Node v22.22.1 is new enough.

## A. Ubuntu in WSL

Open the Ubuntu terminal (as your user, `jugal`).

```bash
cd ~/benchpilot
git status                       # should say "nothing to commit"; if not, tell me before going on
git fetch origin claude/project-thread-xf5esf
git switch claude/project-thread-xf5esf      # first time: git switch -c claude/project-thread-xf5esf --track origin/claude/project-thread-xf5esf

# the install: re-runs the milestone 7 setup, which now adds the packages above to .venv-ros
bash ros2/setup_venvs.sh

# every new terminal
source ros2/env.sh

# build the ROS 2 packages again (the API launch file is new). Coming from an older
# build (milestone 7), clear the old one first, or its benchpilot_ros 0.7.0 shadows the
# new 0.8.0 and the API tests fail with "API did not start":
#     rm -rf ros2/build ros2/install ros2/log
cd ros2 && python -m colcon build && cd .. && source ros2/env.sh
```

Check it (about 3 minutes):

```bash
python -m pytest -q                       # expect: all pass, none skipped
cd ros2 && python -m colcon test && python -m colcon test-result --verbose; cd ..   # expect: 27 tests, 0 failures
```

Run it:

```bash
# the whole plan, plain Python
python -m benchpilot run plans/water_run.yaml

# milestone 11: the plan with a centrifuge spin (uses the 1-second fake arm)
python -m benchpilot run plans/water_spin_run.yaml --arm fake

# milestone 12: a normal cycle, then a slippery plate (it slips, the arm stops, exit code 1)
python -m benchpilot.sim run --headless
python -m benchpilot.sim run --headless --plate-friction 0.03

# milestones 8 and 9: the API and the dashboard (Ctrl+C stops it)
python -m benchpilot serve
#   then, in your Windows browser: http://localhost:8000  (and http://localhost:8000/docs)

# the same API over ROS 2 (zone lock + workcell + API in one terminal)
ros2 launch benchpilot_ros api.launch.py
```

In the dashboard, try **Launch run** with no fault, then with *step arm_ot2_to_reader → drop_plate*:
the run should stop with `PLATE_DROPPED` in red.

## B. Windows, plain mode (Command Prompt)

```bat
cd C:\Users\jugal\Desktop\Projects\Robots\benchpilot
git status
git fetch origin claude/project-thread-xf5esf
git switch claude/project-thread-xf5esf
:: first time: git switch -c claude/project-thread-xf5esf --track origin/claude/project-thread-xf5esf

.venv\Scripts\activate.bat

:: the install: adds the packages above to .venv
python -m pip install -r requirements.txt

:: check it (about 3 minutes)
python -m pytest -q

:: run it
python -m benchpilot run plans\water_run.yaml
python -m benchpilot run plans\water_spin_run.yaml --arm fake
python -m benchpilot.sim run --headless --plate-friction 0.03

:: watch the friction grip in 3D (normal, then slippery: the plate slides out on the lift)
python -m benchpilot.sim view
python -m benchpilot.sim view --plate-friction 0.03

:: the API and dashboard (Ctrl+C stops it), then open http://localhost:8000
python -m benchpilot serve
```

If you run both A and B, stop one `serve` before starting the other: both use port 8000.
