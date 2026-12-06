"""SimOT2: the OT-2 driver backed by Opentrons' own protocol simulator.

run_protocol: runs the protocol file through the simulator (in a separate
process), then turns the simulator's log into "how many microlitres ended
up in each well of the plate on slot 1" and stores that on the shared bench,
so the plate reader can later measure it.

validate (preflight): runs the same simulation without touching the plate,
so a broken protocol (a misspelled labware name, a wrong API version, no
plate on slot 1, an overfilled well) is caught before anything moves.

Which Python runs the simulator: by default the same one as BenchPilot. Set
`python=` (or the environment variable BENCHPILOT_OT2_PYTHON) to use another
one. The ROS 2 version needs this: ROS 2 Lyrical uses Python 3.14, where
Opentrons 8.8.2's simulator crashes (asyncio.get_child_watcher was removed
in 3.14), so there the simulator runs in a separate Python 3.11. Only this
worker process uses that Python; nothing else changes.
"""

from __future__ import annotations

import importlib.util
import json
import os
import subprocess
import sys
import threading
from pathlib import Path
from typing import Any

from . import world as W
from .base import Command, Driver, DriverState, DriverStatus, Result

WORKER = Path(__file__).with_name("ot2_sim_worker.py")
MARKER = "BENCHPILOT_RESULT "
OT2_PYTHON_ENV = "BENCHPILOT_OT2_PYTHON"


def ot2_python(python: str | None = None) -> str:
    """The Python that runs Opentrons' simulator: `python` if given, else
    $BENCHPILOT_OT2_PYTHON, else the Python running BenchPilot."""
    return python or os.environ.get(OT2_PYTHON_ENV) or sys.executable


def volumes_from_moves(moves: list[dict[str, Any]], slot: str) -> dict[str, float]:
    """Add up the simulator's liquid moves for one deck slot: + for each
    dispense into a well, - for each aspirate out of it."""
    vols: dict[str, float] = {}
    for m in moves:
        if m["slot"] != slot:
            continue
        sign = 1 if m["kind"] == "dispense" else -1
        vols[m["well"]] = round(vols.get(m["well"], 0.0) + sign * m["volume_ul"], 3)
    return {w: v for w, v in vols.items() if abs(v) > 1e-9}


class SimOT2(Driver):
    supported_actions = frozenset({"run_protocol"})
    retry_safe_actions = frozenset()  # a protocol run is never repeated automatically

    def __init__(
        self,
        name: str = "ot2",
        *,
        world: W.FakeWorld | None = None,
        base_dir: str | Path = ".",
        plate_slot: str = "1",
        python: str | None = None,
    ) -> None:
        self.name = name
        self.python = ot2_python(python)
        self.world = world or W.FakeWorld()
        self.base_dir = Path(base_dir)
        self.plate_slot = plate_slot
        self._state = DriverState.DISCONNECTED
        self._detail = ""
        self._proc: subprocess.Popen | None = None
        self._aborted = threading.Event()
        self._lock = threading.Lock()

    # --- contract ---------------------------------------------------------

    def connect(self) -> None:
        if self.python == sys.executable:
            if importlib.util.find_spec("opentrons") is None:
                raise ConnectionError("the 'opentrons' package is not installed in this Python")
        else:
            try:
                check = subprocess.run(
                    [self.python, "-I", "-c", "import importlib.util, sys; "
                     "sys.exit(0 if importlib.util.find_spec('opentrons') else 1)"],
                    capture_output=True, timeout=30, creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0))
            except (OSError, subprocess.TimeoutExpired) as exc:
                raise ConnectionError(f"can't start the OT-2 simulator's Python {self.python}: {exc}") from None
            if check.returncode != 0:
                raise ConnectionError(f"the 'opentrons' package is not installed in {self.python}")
        self._aborted.clear()
        self._set(DriverState.IDLE, "Opentrons simulator ready")

    def status(self) -> DriverStatus:
        with self._lock:
            return DriverStatus(name=self.name, state=self._state, detail=self._detail)

    def validate(self, cmd: Command) -> Result:
        if cmd.action != "run_protocol":
            return Result(ok=True)
        sim, problem = self._simulate(cmd)
        if problem:
            return problem
        return Result(ok=True, message="protocol simulates cleanly", data=self._summary(sim))

    def execute(self, cmd: Command, timeout_s: float) -> Result:
        if self._state == DriverState.DISCONNECTED:
            raise ConnectionError(f"{self.name} is not connected")
        if cmd.action not in self.supported_actions:
            return Result(ok=False, message=f"{self.name} does not know action '{cmd.action}'", error_code="UNKNOWN_ACTION")
        if self.world.plate_location != W.OT2_SLOT_1:
            return Result(ok=False, message=f"no plate in slot {self.plate_slot}", error_code="NO_PLATE")
        # Zone lock: the OT-2 owns its working space for the whole protocol run.
        if not self.world.zone.acquire(self.name):
            return Result(ok=False, message=f"the OT-2 zone is in use by {self.world.zone.holder}; "
                                            "not starting the protocol", error_code="ZONE_LOCKED")
        try:
            return self._run_protocol(cmd)
        finally:
            self.world.zone.release(self.name)

    def _run_protocol(self, cmd: Command) -> Result:
        self._set(DriverState.BUSY, f"simulating {cmd.params.get('protocol')}")
        sim, problem = self._simulate(cmd)
        if problem:
            if self._state == DriverState.BUSY:
                self._set(DriverState.ERROR, problem.message)
            return problem

        info = sim["labware"][self.plate_slot]
        added = volumes_from_moves(sim["liquid_moves"], self.plate_slot)
        with self.world.lock:
            plate = self.world.plate
            plate.load_name = info["load_name"]
            plate.well_shape = info["well_shape"]
            plate.well_diameter_mm = info["well_diameter_mm"]
            plate.well_x_mm, plate.well_y_mm = info["well_x_mm"], info["well_y_mm"]
            plate.well_max_ul = info["well_max_ul"]
            for well, v in added.items():
                plate.volumes_ul[well] = round(plate.volumes_ul.get(well, 0.0) + v, 3)
            volumes = dict(plate.volumes_ul)
        self.world.notify("volumes")  # e.g. the MuJoCo plate tints its wells
        self._set(DriverState.IDLE, "ready")
        return Result(ok=True, message="protocol run (simulated)",
                      data={**self._summary(sim), "volumes_ul": volumes})

    def abort(self) -> None:
        self._aborted.set()
        proc = self._proc
        if proc is not None and proc.poll() is None:
            proc.kill()  # stop the simulation immediately
        self._set(DriverState.ABORTED, "abort requested")

    # --- helpers ----------------------------------------------------------

    def _simulate(self, cmd: Command) -> tuple[dict[str, Any], Result | None]:
        """Run the worker. Returns (simulation, None) or ({}, a failed Result)."""
        rel = cmd.params.get("protocol")
        if not rel:
            return {}, Result(ok=False, message="step has no 'protocol' parameter", error_code="BAD_PARAMS")
        path = (self.base_dir / rel).resolve()
        if not path.is_file():
            return {}, Result(ok=False, message=f"protocol file not found: {path}", error_code="PROTOCOL_NOT_FOUND")

        # -I: isolated mode, so nothing from the current folder shadows real modules.
        self._proc = subprocess.Popen(
            [self.python, "-I", str(WORKER), str(path)],
            stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, encoding="utf-8",
            creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0),
        )
        out, err = self._proc.communicate()
        code, self._proc = self._proc.returncode, None
        if self._aborted.is_set():
            return {}, Result(ok=False, message="simulation aborted", error_code="ABORTED")

        line = next((l for l in reversed(out.splitlines()) if l.startswith(MARKER)), None)
        if line is None:
            tail = " | ".join(err.strip().splitlines()[-3:])
            return {}, Result(ok=False, message=f"simulator crashed (exit {code}): {tail}", error_code="SIM_CRASHED")
        sim = json.loads(line[len(MARKER):])
        if not sim["ok"]:
            return {}, Result(ok=False, message=f"protocol rejected by Opentrons simulator: "
                                                f"{sim['error_type']}: {sim['error']}", error_code="PROTOCOL_ERROR")

        plate = sim["labware"].get(self.plate_slot)
        if plate is None:
            return {}, Result(ok=False, message=f"protocol never pipettes into a plate on slot {self.plate_slot}",
                              error_code="PROTOCOL_ERROR")
        if plate["is_tiprack"] or plate["n_wells"] != 96:
            return {}, Result(ok=False, message=f"slot {self.plate_slot} holds {plate['load_name']}, "
                                                f"not a 96-well plate", error_code="PROTOCOL_ERROR")
        vols = volumes_from_moves(sim["liquid_moves"], self.plate_slot)
        over = sorted(w for w, v in vols.items() if v > plate["well_max_ul"])
        if over:
            return {}, Result(ok=False, message=f"wells would overflow (> {plate['well_max_ul']} uL): {over}",
                              error_code="PROTOCOL_ERROR")
        return sim, None

    def _summary(self, sim: dict[str, Any]) -> dict[str, Any]:
        vols = volumes_from_moves(sim["liquid_moves"], self.plate_slot)
        return {
            "simulator": f"opentrons {sim['opentrons_version']}",
            "plate": sim["labware"][self.plate_slot]["load_name"],
            "wells_filled": len(vols),
            "total_dispensed_ul": round(sum(vols.values()), 1),
            "tips_used": sim["tips_used"],
            "log_lines": len(sim["log"]),
        }

    def _set(self, state: DriverState, detail: str) -> None:
        with self._lock:
            self._state = state
            self._detail = detail
