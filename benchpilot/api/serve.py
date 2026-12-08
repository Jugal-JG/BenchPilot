"""`python -m benchpilot serve`: the REST API and dashboard on this computer (plain Python mode).

    python -m benchpilot serve                 http://127.0.0.1:8000  (dashboard at /, API docs at /docs)
    python -m benchpilot serve --port 8080

For the ROS 2 mode (Ubuntu), use `ros2 launch benchpilot_ros api.launch.py` instead:
it starts the zone lock, the workcell and this same API over ROS 2 in one go.

Both load `.env` from the project folder first (see benchpilot/envfile.py), so the
plan assistant's model and API key can live there; your real environment wins.
"""

from __future__ import annotations

import argparse
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parents[2]


def add_arguments(p: argparse.ArgumentParser) -> None:
    p.add_argument("--host", default="127.0.0.1",
                   help="address to listen on (default 127.0.0.1: this computer only)")
    p.add_argument("--port", type=int, default=8000)
    p.add_argument("--runs-dir", default=None, help="where run logs go (default: runs/ in the project folder)")
    p.add_argument("--ot2-python", default=None, metavar="PYTHON",
                   help="the Python that runs Opentrons' simulator (default: $BENCHPILOT_OT2_PYTHON, else this one)")
    p.add_argument("--dashboard", default=str(ROOT / "dashboard" / "dist"),
                   help="the built dashboard folder (default: dashboard/dist)")


def load_local_env(root: str | Path = ROOT) -> Any:
    """Load <root>/.env (if there is one) and say which names it set. Never prints values."""
    from ..envfile import FILENAME, load_env_file

    result = load_env_file(Path(root) / FILENAME)
    print(f"Settings: {result.summary()}")
    return result


def build_app(manager: Any, dashboard: str | None) -> Any:
    from .app import create_app
    from .assistant_routes import make_assistant

    service = make_assistant(manager)
    a = service.assistant
    print(f"Plan assistant: on ({a.model_name})" if a.available else f"Plan assistant: off ({a.reason})")
    return create_app(manager, dashboard_dir=dashboard, assistant=service)


def serve(app: Any, manager: Any, host: str, port: int) -> int:
    import uvicorn

    print(f"BenchPilot API ({manager.mode} mode): http://{host}:{port}   (API docs: http://{host}:{port}/docs)")
    print("Every number is a simulation number. Ctrl+C to stop (a run that is going is aborted first).")
    try:
        uvicorn.run(app, host=host, port=port, log_level="warning")
    finally:
        if manager.busy:
            print("aborting the run that is still going...")
            manager.abort()
            manager.wait(30)
    return 0


def cmd_serve(args: argparse.Namespace) -> int:
    from .runner import PlainBackend, RunManager

    load_local_env(ROOT)
    manager = RunManager(PlainBackend(ot2_python=args.ot2_python), root=ROOT, runs_dir=args.runs_dir)
    return serve(build_app(manager, args.dashboard), manager, args.host, args.port)
