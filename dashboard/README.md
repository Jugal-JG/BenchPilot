# BenchPilot dashboard

A web page for running and watching BenchPilot on your own computer:

- **Launch**: pick a plan, the arm and OT-2 backends, faults to inject on purpose, and a step timeout.
- **Live run**: the current step, each step's outcome, each machine's status, the volume check, and the failure category the moment a run stops. Abort stops the run safely.
- **3D bench** (MuJoCo arm): the arm, plate and machines beside the steps and the log, live or replayed.
- **History**: past runs from the log files; open one to replay it.
- **Plan assistant**: paste a protocol, read the checked draft, edit it, and approve it to save the plan. It never starts a run.

Updates arrive over a WebSocket from the API, so nothing polls. **Simulation only: every number on the page is a simulation number.**

It is React + TypeScript, built with Vite. The built page (`dist/`) is committed, so
**you don't need Node.js or npm just to use it**: start the API and open the page.

```bat
:: Windows Command Prompt (plain Python)
python -m benchpilot serve
:: then open http://localhost:8000
```

```bash
# Ubuntu, over ROS 2
ros2 launch benchpilot_ros api.launch.py
# then open http://localhost:8000 (on Windows too)
```

With the MuJoCo arm the page shows the bench in 3D beside the run (drawn in the browser
with three.js from poses the API sends); the **Bench** menu picks the bench with or
without the centrifuge, and **Arm pace** how fast the arm moves. The MuJoCo window
stays separate and optional: `python -m benchpilot.sim view`.

## Changing the dashboard (needs Node.js 22.12 or newer, and npm)

```bash
cd dashboard
npm ci              # installs exactly what package-lock.json lists into dashboard/node_modules
npm run dev         # http://localhost:5173, reloads as you edit; the API must run on port 8000
npm test            # the dashboard's tests (no browser needed)
npm run build       # rebuilds dist/, which the API serves; commit dist/ with your change
```

What `npm ci` installs (only into `dashboard/node_modules`, nothing system-wide):
react and react-dom 19.2.9 and three 0.187.0 (the page), and for building and checking it vite 8.3.8,
@vitejs/plugin-react 6.3.0, typescript 7.0.2, @types/react 19.2.7 and
@types/react-dom 19.2.3 and @types/three 0.187.0, plus the packages these need.

## Tests

`npm test` replays messages the real API pushed during two runs (one DONE, one with
an injected `drop_plate`), recorded in `tests/fixtures/` by
`python scripts/record_dashboard_fixtures.py`, through the same code the page uses, and
renders the run panel to HTML. It checks that steps go running → ok as updates
arrive, that `PLATE_DROPPED` shows the moment the run stops, that the fault picker
follows the API's rules, and that a late update never moves a finished run back, and that a draft with an
impossible volume (recorded from the API's checker) shows its error and can't be approved.
`tests/bench3d.test.mjs` does the same for the 3D view, with the messages of a spin
plan run on the bench with the centrifuge: the rotor's speed reaches the plan's
1000 rpm, a fast rotor is drawn slowed and lands at its true angle once it slows,
replay finds the right frame and well colours at any time, the live feed never goes
back in time, and the panel says SIMULATION.
The Python test `tests/test_dashboard.py` checks the API serves the built page and
that the recorded fixtures still match what the API sends.

## Files

```
dashboard/
  index.html, vite.config.ts, tsconfig.json, package.json, package-lock.json
  src/
    main.tsx              starts React
    App.tsx               the page: launch + history on the left, the run and the 3D bench side by side
    components/
      LaunchPanel.tsx     plan, arm, OT-2, faults, step timeout, Launch
      RunPanel.tsx        state, failure category, steps, machines, QC, events, Abort
      HistoryPanel.tsx    past runs from the log files; click one to open it
      AssistantPanel.tsx  paste a protocol, the checked draft, edit, approve and save
      BenchView.tsx       the bench in 3D (three.js), live or replayed, labelled SIMULATION
    bench3d.ts            no React or three.js: decoding the scene, rotor drawing, replay, the live pose feed
    logic.ts              no React: fault rules, the live-update reducer, formatting
    api.ts                calls to /api, and the WebSocket address
    useLive.ts            the WebSocket (reconnects by itself)
    types.ts              what the API sends
    styles.css            light and dark
  tests/
    dashboard.test.mjs    the tests (node --test)
    bench3d.test.mjs      the 3D view's tests
    render.tsx            renders the panels to HTML for the tests
    fixtures/             messages recorded from the real API, and two answers of its plan checker
  dist/                   the built page (committed; `npm run build` remakes it)
```
