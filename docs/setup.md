# Setup

BenchPilot runs on your own computer. Nothing is hosted: the API and the
Grafana stack listen on `127.0.0.1` only. Pick the setup that fits:

- **Windows (Command Prompt)**: plain Python. Runs, chaos tests, reports, the
  API and dashboard, the plan assistant, and the 3D viewer.
- **Linux or WSL (bash)**: the same, plus ROS 2 on Ubuntu 26.04.
- **Grafana**: on either, with Docker.

## Requirements

| Need | Version | For |
|---|---|---|
| Python | 3.11 (3.10 works) | everything; Opentrons 8.8.2 does not run on 3.12+ |
| Git | any | getting the code |
| Docker (Desktop on Windows) | with Compose v2 | only the Grafana dashboard |
| Node.js and npm | 22.12+ | only to change the dashboard page; the built page is committed |
| ROS 2 Lyrical on Ubuntu 26.04 | | only the ROS 2 version; see [ros2/README.md](../ros2/README.md) |

Python packages go into the project's own virtual environment, never system-wide.

| File | What it installs | When |
|---|---|---|
| `requirements.txt` | mujoco, opentrons 8.8.2, pydantic, pyyaml, matplotlib, pytest, fastapi, uvicorn, httpx2, langchain-core | always |
| `requirements-llm.txt` | langchain, langchain-google-genai | to use a real model in the plan assistant |
| `requirements-grafana.txt` | psycopg | to run the Grafana exporter outside Docker, or its database tests |

## Windows (Command Prompt)

```bat
git clone https://github.com/Jugal-JG/BenchPilot.git benchpilot
cd benchpilot
py -3.11 -m venv .venv
.venv\Scripts\activate.bat
python -m pip install -r requirements.txt
```

In every new terminal: `cd` to the folder and run `.venv\Scripts\activate.bat`.

Check it:

```bat
python scripts\check_setup.py         :: versions, a small physics test, opentrons_simulate --help
python -m mujoco.viewer               :: should open an empty 3D window; close it
python -m pytest -q                   :: the test suite, a few minutes
python -m benchpilot run plans\water_run.yaml
```

Opentrons keeps its settings in `C:\Users\<you>\.opentrons`; on first use the
simulator prints "robot_settings.json not found. Loading defaults", which is normal.

## Linux or WSL (bash)

```bash
git clone https://github.com/Jugal-JG/BenchPilot.git benchpilot
cd benchpilot
python3.11 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
python -m pytest -q
python -m benchpilot run plans/water_run.yaml
```

In WSL, keep the clone on Ubuntu's own disk (`~/`), not under `/mnt/c/`:
builds and tests there are much faster. A browser on Windows reaches servers in
WSL at `http://localhost:<port>`.

For ROS 2, use the two environments `ros2/setup_venvs.sh` creates instead of
`.venv` (`source ros2/env.sh` in every terminal); see [ros2/README.md](../ros2/README.md).

## Plan assistant model

```bat
python -m pip install -r requirements-llm.txt
copy .env.example .env
notepad .env
```

On Linux: `cp .env.example .env` and edit it. Paste your key after
`GOOGLE_API_KEY=` (or set `BENCHPILOT_LLM` and the key for another provider, as
`.env.example` describes). `python -m benchpilot serve` and the ROS 2 API node
read `.env` from the project folder at startup and print which names they
loaded, never the values:

```text
Settings: loaded BENCHPILOT_LLM, GOOGLE_API_KEY from .env (values not shown)
Plan assistant: on (google_genai:gemini-3.5-flash-lite)
```

Values already set in your environment win over `.env`, and an empty value
counts as not set.

## Grafana

See [grafana/README.md](../grafana/README.md). In short: install Docker, run
any BenchPilot command once so `runs/` exists, then
`docker compose -f grafana/docker-compose.yml up -d --build` and open
http://127.0.0.1:3000.

## Running Windows and WSL side by side

Both `serve` commands use port 8000 and the Grafana stack uses ports 3000 and
5433, so run only one copy of each at a time. The Windows and WSL clones keep
separate `runs/` folders.
