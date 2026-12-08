"""BenchPilot's REST API (milestone 8) and live updates for the dashboard (milestone 9).

    GET  /api/plans                   the plans in plans/
    POST /api/runs                    start a run          {"plan": "water_run", "faults": [...], ...}
    GET  /api/runs/current            the run that is going (or the last one), live
    GET  /api/runs/{run_id}           one run, live or rebuilt from its log
    POST /api/runs/current/abort      abort the run that is going (also /api/runs/{run_id}/abort)
    GET  /api/runs                    run history, from the log files
    GET  /api/health                  mode (plain or ros), busy or not
    GET  /api/faults                  the faults that can be injected, and the failure categories
    GET  /api/sim/scene?setup=standard the MuJoCo bench for the dashboard's 3D view (drawn parts, meshes);
                                      setup=centrifuge for the bench with the centrifuge
    GET  /api/runs/{run_id}/motion    a run's recorded 3D motion (MuJoCo arm runs), for replay
    WS   /api/ws                      every change to the current run, pushed as it happens,
                                      and the 3D view's frames ("bench", "bench_wells")

One run at a time: a second start while a run is going gets 409 Conflict.
It listens on 127.0.0.1 only (this computer). Every number is a simulation number.
"""

from __future__ import annotations

import asyncio
import contextlib
from pathlib import Path
from typing import Any, Literal

from fastapi import FastAPI, HTTPException, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse, JSONResponse
from fastapi.staticfiles import StaticFiles

from .. import __version__
from ..faults import MACHINE_FAULTS, STEP_FAULTS, FailureCategory, FaultKind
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

    @app.get("/api/faults")
    def faults() -> dict[str, Any]:
        return fault_menu()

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

    @app.get("/api/runs/{run_id}/motion")
    def run_motion(run_id: str) -> dict[str, Any]:
        try:
            return manager.motion(run_id)
        except LookupError as exc:
            raise HTTPException(404, {"error": "no_motion", "message": str(exc)}) from None

    @app.get("/api/sim/scene")
    def sim_scene(setup: Literal["standard", "centrifuge"] = "standard") -> dict[str, Any]:
        try:
            from ..sim.view3d import scene_for_browser

            return scene_for_browser(setup=setup)
        except Exception as exc:  # e.g. MuJoCo missing from this Python
            raise HTTPException(503, {"error": "no_scene", "message": f"can't build the 3D bench: {exc}"}) from None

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
                                    "run": manager.current(), "simulated": True, "bench": manager.bench_now()})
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


FAULT_TEXT = {
    FaultKind.HANG: "the machine stops answering until it is aborted (the step times out)",
    FaultKind.ERROR: "the machine reports a failure that can't be retried",
    FaultKind.TRANSIENT: "the machine reports a 'try again' failure (retried if the step allows)",
    FaultKind.DROP_PLATE: "the arm drops the plate mid-move (plate moves only)",
    FaultKind.DISCONNECT: "the connection to the machine is lost mid-step",
    FaultKind.CONNECT_FAIL: "the machine can't connect during preflight",
    FaultKind.STATUS_GLITCH: "the machine says BUSY a few times before IDLE (preflight retries)",
    FaultKind.ABORT_HANG: "the machine's abort itself never returns",
}

CATEGORY_TEXT = {
    FailureCategory.PREFLIGHT_FAILED: "a machine was missing, not ready or misconfigured before anything moved",
    FailureCategory.TIMEOUT: "a step took longer than its timeout",
    FailureCategory.PLATE_DROPPED: "the arm lost the plate",
    FailureCategory.DISCONNECTED: "contact with a machine was lost mid-run",
    FailureCategory.DRIVER_ERROR: "a machine reported a failure",
    FailureCategory.DRIVER_EXCEPTION: "driver code crashed (a bug)",
    FailureCategory.OPERATOR_ABORT: "a person stopped the run",
}


def fault_menu() -> dict[str, Any]:
    """The faults that can be injected, and what each failure category means (for the dashboard)."""
    return {
        "step_faults": [{"kind": k.value, "text": FAULT_TEXT[k]} for k in STEP_FAULTS],
        "machine_faults": [{"kind": k.value, "text": FAULT_TEXT[k]} for k in MACHINE_FAULTS],
        "categories": {c.value: CATEGORY_TEXT[c] for c in FailureCategory},
        "rules": ["step faults go on a step (not preflight); drop_plate only on move_plate steps",
                  "machine faults go on a machine",
                  "the OT-2's faults need the stand-in OT-2 (ot2: fake): Opentrons' simulator can't take them"],
    }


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
