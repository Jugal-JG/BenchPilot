# Grafana dashboard

A Grafana dashboard over BenchPilot's run logs: how chaos and batch runs
ended, whether each ended the way the safety rules predict, retries, timeouts
and aborts per machine, step timings, physics time of arm moves, and the
reader's volume checks.

> **Simulated data only.** Every run used simulated or stand-in machines, and
> every failure was injected on purpose (or came from a physics setting such as
> low plate friction). With no faults injected, every run ends DONE. The
> dashboard shows how BenchPilot handled the faults it was given; it is not a
> measure of how reliable a real workcell is. Its banner says so.

## How it works

```
runs/**/*.jsonl  --->  exporter  --->  PostgreSQL  --->  Grafana
 (run logs)           every 10 s       (benchpilot       (provisioned datasource
                      new/changed       schema)            and dashboard)
                      logs only
```

`docker compose` starts three containers, all bound to `127.0.0.1`:

| Container | What it does |
|---|---|
| `postgres` | PostgreSQL 18 holding the exported runs. It is a cache of the logs: delete it and the exporter rebuilds it. Port 5433 on this computer. |
| `exporter` | `python -m benchpilot.metrics /runs --watch 10`: reads the project's `runs/` folder (read-only) and copies new or changed logs into PostgreSQL; removes rows for deleted logs. |
| `grafana` | Grafana 13.4 with the datasource (a read-only login) and the dashboard provisioned from this folder. Port 3000. |

## Start it

You need Docker with Compose v2 (Docker Desktop on Windows, or Docker Engine
in WSL/Linux). The containers download about 1 GB of images the first time.

From the project folder, make some runs first (the stack needs `runs/` to exist):

```bat
:: Windows, Command Prompt, with the venv active
python -m benchpilot chaos plans\water_run.yaml --runs 300
python -m benchpilot batch plans\water_run.yaml --runs 45
docker compose -f grafana/docker-compose.yml up -d --build
```

```bash
# Linux / WSL
python -m benchpilot chaos plans/water_run.yaml --runs 300
python -m benchpilot batch plans/water_run.yaml --runs 45
docker compose -f grafana/docker-compose.yml up -d --build
```

Open **http://127.0.0.1:3000**. The dashboard *BenchPilot: simulated runs* is
the home page; no login is needed to view it (log in as `admin` / `admin` to
edit). New runs appear within about 10 seconds of finishing, and the page
refreshes every 30 seconds.

Use the **Batch** menu to pick one or more `chaos-…` / `batch-…` folders
(`single runs` is every log directly in `runs/`), and the time picker to narrow
by when runs started. The default range is the last 30 days.

```bat
docker compose -f grafana/docker-compose.yml logs -f exporter   :: what the exporter is doing
docker compose -f grafana/docker-compose.yml down               :: stop (keeps the database)
docker compose -f grafana/docker-compose.yml down -v            :: stop and delete the database (rebuilt on next start)
```

## Panels

| Panel | Shows |
|---|---|
| Runs, Runs with injected faults | counts in the selected batches and time range |
| Ended as the safety rules predict | share of chaos and batch runs whose outcome matches `predict_outcome()` for their injected faults; anything under 100% is a bug |
| Failed without a category | runs that stopped without a failure category; should be 0 |
| Retries | step retries plus preflight status re-checks |
| Plates within volume tolerance | share of checked plates where every well was within tolerance |
| How the runs ended | DONE or the failure category, per run |
| Injected faults and how those runs ended | scenario, outcome, predicted outcome, runs |
| Retries, timeouts and aborts by machine | per machine: step retries, status re-checks, timeouts, aborts sent during safe stops |
| Step timings | per step: runs, median, p95 and max computer time, median physics time |
| Run duration | computer time per run, by kind (single, chaos, batch) |
| Arm moves and spins in physics time | MuJoCo's simulated seconds per arm move or spin |
| Volume check per plate, Volume checks by batch | mean, lowest and highest well volume; plates passed; worst CV; wells out of tolerance |
| Recent runs | the newest 500 runs with their log file |
| Logs not counted | logs still being written, cut off, unreadable, or not BenchPilot logs |

Chaos and batch runs use instant stand-ins for the OT-2 and the reader, so their
step times are near zero; step timings and physics time mean the most for runs
made with `python -m benchpilot run` or `batch` with the MuJoCo arm (the default).

## Run the exporter yourself

The compose stack runs the exporter for you. To export by hand instead (for
example from the WSL copy while the stack runs on Windows), install psycopg into
your venv and point it at the stack's PostgreSQL on port 5433:

```bat
python -m pip install -r requirements-grafana.txt
python -m benchpilot export runs                     :: once
python -m benchpilot export runs --watch 10          :: keep going (Ctrl+C stops)
```

`--db` (or `BENCHPILOT_DATABASE_URL`) takes any PostgreSQL connection string;
the default is `postgresql://benchpilot:benchpilot@127.0.0.1:5433/benchpilot`.

## Tables

All in the `benchpilot` schema; one row per…

| Table | Row | Key columns |
|---|---|---|
| `log_files` | log file | `log_file` (path under `runs/`), `status` (complete, incomplete, corrupt, unknown), `reason` |
| `runs` | complete run | `batch`, `kind`, `plan`, `started_at`, `outcome`, `expected_outcome`, `failed_step`, `duration_s`, `qc_passed`, `faults`, `scenario`, `arm` |
| `steps` | step of a run | `step_id`, `step_index`, `machine`, `result` (ok, failed, timeout), `attempts`, `duration_s`, `sim_seconds` |
| `machine_events` | retry, timeout or abort | `machine`, `step_id`, `kind`, `detail` |
| `qc` | volume check | `passed`, `wells_checked`, `wells_out_of_tolerance`, `mean_ul`, `min_ul`, `max_ul`, `cv_pct` |

## Troubleshooting

- **`exporter` exits with "bind source path does not exist"**: `runs/` doesn't
  exist yet. Run any BenchPilot command once, then `up -d` again.
- **Port 3000 or 5433 is taken**: change the left-hand port in
  `docker-compose.yml` (for example `"127.0.0.1:3001:3000"`).
- **No data**: check the Batch menu and the time range, then
  `docker compose -f grafana/docker-compose.yml logs exporter`.
- **Changed the dashboard in the browser**: provisioned dashboards can't be
  saved from the UI. Export the JSON and replace
  `dashboards/benchpilot-simulated-runs.json`, then restart Grafana.

## Files

```
grafana/
  docker-compose.yml                         the three containers
  exporter.Dockerfile                        the exporter image (Python 3.11 + psycopg + BenchPilot's code)
  exporter.Dockerfile.dockerignore           only the exporter's code goes into the image
  postgres-init/01-grafana-reader.sql        the read-only login Grafana uses
  provisioning/datasources/benchpilot.yml    the PostgreSQL datasource
  provisioning/dashboards/benchpilot.yml     loads every dashboard in dashboards/
  dashboards/benchpilot-simulated-runs.json  the dashboard
```

The exporter is `benchpilot/metrics.py`; its tests are `tests/test_metrics.py`.
