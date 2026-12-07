# BenchPilot dashboard (milestones 9 and 10)

A web page for BenchPilot on your own computer: the plans, a launch control (with
faults to inject on purpose), the run as it happens (the current step, each step's
outcome, each machine's status, and the failure category the moment a run stops),
the run history from the log files, and the plan assistant (milestone 10: paste a
protocol, read the checked draft, approve it to save the plan; it never starts a run). Updates arrive over a WebSocket from the
API, so nothing polls. **Simulation only: every number on the page is a simulation number.**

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

The MuJoCo window stays separate and optional: `python -m benchpilot.sim view`.

## Changing the dashboard (needs Node.js 22.12 or newer, and npm)

```bash
cd dashboard
npm ci              # installs exactly what package-lock.json lists into dashboard/node_modules
npm run dev         # http://localhost:5173, reloads as you edit; the API must run on port 8000
npm test            # the dashboard's tests (no browser needed)
npm run build       # rebuilds dist/, which the API serves; commit dist/ with your change
```

What `npm ci` installs (only into `dashboard/node_modules`, nothing system-wide):
react and react-dom 19.2.9 (the page), and for building and checking it vite 8.3.8,
@vitejs/plugin-react 6.3.0, typescript 7.0.2, @types/react 19.2.7 and
@types/react-dom 19.2.3, plus the packages these need (about 24 in all).

## Tests

`npm test` replays messages the real API pushed during two runs (one DONE, one with
an injected `drop_plate`), recorded in `tests/fixtures/` by
`python scripts/record_dashboard_fixtures.py`, through the same code the page uses, and
renders the run panel to HTML. It checks that steps go running → ok as updates
arrive, that `PLATE_DROPPED` shows the moment the run stops, that the fault picker
follows the API's rules, and that a late update never moves a finished run back, and that a draft with an
impossible volume (recorded from the API's checker) shows its error and can't be approved.
The Python test `tests/test_dashboard.py` checks the API serves the built page and
that the recorded fixtures still match what the API sends.

## Files

```
dashboard/
  index.html, vite.config.ts, tsconfig.json, package.json, package-lock.json
  src/
    main.tsx              starts React
    App.tsx               the page: launch + history on the left, the run on the right
    components/
      LaunchPanel.tsx     plan, arm, OT-2, faults, step timeout, Launch
      RunPanel.tsx        state, failure category, steps, machines, QC, events, Abort
      HistoryPanel.tsx    past runs from the log files; click one to open it
      AssistantPanel.tsx  milestone 10: paste a protocol, the checked draft, edit, approve and save
    logic.ts              no React: fault rules, the live-update reducer, formatting
    api.ts                calls to /api, and the WebSocket address
    useLive.ts            the WebSocket (reconnects by itself)
    types.ts              what the API sends
    styles.css            light and dark
  tests/
    dashboard.test.mjs    the tests (node --test)
    render.tsx            renders the panels to HTML for the tests
    fixtures/             messages recorded from the real API, and two answers of its plan checker
  dist/                   the built page (committed; `npm run build` remakes it)
```
