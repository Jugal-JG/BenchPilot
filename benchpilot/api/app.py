"""BenchPilot's REST API (milestone 8) and live updates for the dashboard (milestone 9).

    GET  /api/plans                   the plans in plans/
    POST /api/runs                    start a run          {"plan": "water_run", "faults": [...], ...}
    GET  /api/runs/current            the run that is going (or the last one), live
    GET  /api/runs/{run_id}           one run, live or rebuilt from its log
    POST /api/runs/current/abort      abort the run that is going (also /api/runs/{run_id}/abort)
    GET  /api/runs                    run history, from the log files
    GET  /api/health                  mode (plain or ros), busy or not
    WS   /api/ws                      every change to the current run, pushed as it happens

One run at a time: a second start while a run is going gets 409 Conflict.
It listens on 127.0.0.1 only (this computer). Every number is a simulation number.
"""

from __future__ import annotations

import asyncio
import contextlib
from pathlib import Path
from typing import Any

from fastapi import FastAPI, HTTPException, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse, JSONResponse
from fastapi.staticfiles import StaticFiles

from .. import __version__
from .runner import RunBusy, RunManager, RunOptions

QUEUE_SIZE = 500


def create_app(manager: RunManager, *, dashboard_dir: str | Path | None = None,
               assistant: Any | None = None) -> FastAPI:
    app = FastAPI(title="BenchPilot", version=__version__,
                  description="Simulation-only lab workcell. Every number is a simulation number.")
    app.state.manager = manager

    @app.get("/api/health")
    def health() -> dict[str, Any]:
        return {"ok": True, "mode": manager.mode, "busy": manager.busy, "simulated": True,
                "version": __version__, "assistant": assistant is not None and assistant.available}

    @app.get("/api/plans")
    def plans() -> list[dict[str, Any]]:
        return manager.list_plans()

    @app.post("/api/runs", status_code=202)
    def start_run(opts: RunOptions) -> dict[str, Any]:
        try:
            return manager.start(opts)
        except RunBusy as exc:
            raise HTTPException(409, {"error": "busy", "message": str(exc), "run_id": exc.run_id}) from None
        except LookupError as exc:
            raise HTTPException(404, {"error": "unknown_plan", "message": str(exc)}) from None
        except ValueError as exc:
            raise HTTPException(400, {"error": "bad_request", "message": str(exc)}) from None

    @app.get("/api/runs")
    def history(limit: int = 50) -> list[dict[str, Any]]:
        return manager.history(limit=max(1, min(limit, 200)))

    @app.get("/api/runs/current")
    def current() -> dict[str, Any]:
        view = manager.current()
        if view is None:
            raise HTTPException(404, {"error": "no_run", "message": "no run has been started by this server yet"})
        return view

    @app.post("/api/runs/current/abort", status_code=202)
    def abort_current() -> dict[str, Any]:
        return _abort(None)

    @app.get("/api/runs/{run_id}")
    def get_run(run_id: str) -> dict[str, Any]:
        try:
            return manager.get(run_id)
        except LookupError as exc:
            raise HTTPException(404, {"error": "no_run", "message": str(exc)}) from None

    @app.post("/api/runs/{run_id}/abort", status_code=202)
    def abort_run(run_id: str) -> dict[str, Any]:
        return _abort(run_id)

    def _abort(run_id: str | None) -> dict[str, Any]:
        try:
            return manager.abort(run_id)
        except LookupError as exc:
            raise HTTPException(409, {"error": "not_running", "message": str(exc)}) from None

    if assistant is not None:
        from .assistant_routes import add_assistant_routes

        add_assistant_routes(app, assistant)

    @app.websocket("/api/ws")
    async def ws(socket: WebSocket) -> None:
        await socket.accept()
        loop = asyncio.get_running_loop()
        queue: asyncio.Queue[dict[str, Any]] = asyncio.Queue(QUEUE_SIZE)

        def push(message: dict[str, Any]) -> None:  # called from the run's thread
            def put() -> None:
                with contextlib.suppress(asyncio.QueueFull):
                    queue.put_nowait(message)
            loop.call_soon_threadsafe(put)

        unsubscribe = manager.subscribe(push)
        try:
            await socket.send_json({"type": "hello", "mode": manager.mode, "busy": manager.busy,
                                    "run": manager.current(), "simulated": True})
            while True:
                getter = asyncio.ensure_future(queue.get())
                receiver = asyncio.ensure_future(socket.receive_text())
                done, pending = await asyncio.wait({getter, receiver}, return_when=asyncio.FIRST_COMPLETED)
                for task in pending:
                    task.cancel()
                if receiver in done:
                    receiver.result()  # raises WebSocketDisconnect when the tab closes
                    continue  # the browser sends nothing we need; ignore it
                await socket.send_json(getter.result())
        except (WebSocketDisconnect, RuntimeError):
            pass
        finally:
            unsubscribe()

    _mount_dashboard(app, dashboard_dir)
    return app


def _mount_dashboard(app: FastAPI, dashboard_dir: str | Path | None) -> None:
    """Serve the built dashboard (dashboard/dist) at /, if it has been built."""
    dist = Path(dashboard_dir) if dashboard_dir else None
    if dist is None or not (dist / "index.html").is_file():
        @app.get("/", include_in_schema=False)
        def no_dashboard() -> JSONResponse:
            return JSONResponse({"message": "BenchPilot API is running. The dashboard is not built yet "
                                            "(see dashboard/README.md); the API docs are at /docs.",
                                 "simulated": True})
        return
    if (dist / "assets").is_dir():
        app.mount("/assets", StaticFiles(directory=dist / "assets"), name="assets")

    @app.get("/", include_in_schema=False)
    def index() -> FileResponse:
        return FileResponse(dist / "index.html")
