"""MujocoArm: the SO-101 arm driver, backed by the MuJoCo bench (milestone 5).

It speaks the same four calls as every other machine, so the orchestrator
does not change:

  connect()            build the physics bench (once), check it agrees with the
                       orchestrator about where the plate is
  status()             IDLE / BUSY / ..., and whether the gripper holds the plate
  execute(cmd, t)      "move_plate" (source -> destination) or "home" (park the arm)
  abort()              stop mid-move: the arm freezes where it is, jaws closed; a carried plate stays in them

plus the optional validate(): a preflight check that every move names places
the arm has taught poses for.

ALL NUMBERS FROM THIS DRIVER ARE SIMULATION NUMBERS (MuJoCo physics, not a real robot).

Checks on every move, before anything moves:
  * the orchestrator's record of the plate (world.plate_location) and the physics
    must agree, and the plate must be at the move's source;
  * the reader tray must be open if the move uses it;
  * zone lock: if the move's path passes through the OT-2's working space, the arm
    first takes the OT-2 zone. If the OT-2 holds it (its protocol is running) the move
    is refused. The arm gives the zone back only once the physics shows no part of
    it (or of a plate it carries) inside the OT-2.
During the move: the grasp check (is the plate really between the jaws?) when they
close, and (milestone 12, friction grip) every physics step of the carry: a plate that
slips in the jaws stops the arm where it is and fails the move with PLATE_SLIPPED.
After it: is the plate where the move should leave it?

Faults from milestone 2 happen in the physics: drop_plate lets go of the plate
mid-carry and it falls; hang freezes the arm mid-carry, plate in hand, until abort();
disconnect stops answering mid-carry. error and transient are reported before moving.
"""

from __future__ import annotations

import threading
import time
from collections import Counter
from typing import Any, Callable

from ..faults import FaultInjector, FaultKind
from ..sim.bench import Bench, BenchAborted, BenchError
from ..sim.layout import CENTRIFUGE_PLACE as CENTRIFUGE
from ..sim.layout import nests
from . import world as W
from .base import Command, Driver, DriverState, DriverStatus, Result

_NEVER = threading.Event()  # never set (used by the abort_hang fault)
VIEWER_FPS = 60  # how often an open viewer window is refreshed while the arm moves


class _Stopped(Exception):
    """Internal: a move ended early because abort() was called."""


class MujocoArm(Driver):
    supported_actions = frozenset({"home", "move_plate"})
    retry_safe_actions = frozenset()  # an arm move is never blindly repeated

    def __init__(
        self,
        name: str = "arm",
        *,
        world: W.FakeWorld | None = None,
        faults: FaultInjector | None = None,
        speed: float | None = None,
        setup: str = "standard",
    ) -> None:
        """speed: None = as fast as the computer can (no window); 1.0 = real time (for the viewer).
        setup: the bench (sim/layout.py): "standard", or "centrifuge" (adds the centrifuge, and
        the rail the arm slides on to reach it)."""
        from ..sim.layout import check_setup

        self.setup = check_setup(setup)
        self.name = name
        self.world = world or W.FakeWorld()
        self.faults = faults or FaultInjector()
        self.speed = speed
        self.bench: Bench | None = None  # built by build() or the first connect()
        self.viewer = None  # a mujoco.viewer handle, if a window is open
        #: Called with {"kind": "frame", "t", "p"} about 30 times per simulated second (plus "key": True
        #: on a frame that must not be skipped, like the end of a move), and with
        #: {"kind": "wells", "rgb"} when the wells change colour: the dashboard's 3D view
        #: (benchpilot/sim/view3d.py). Called on the physics thread; it must be quick.
        self.motion: Callable[[dict[str, Any]], None] | None = None
        self._tap = None
        self.executions: Counter[str] = Counter()  # step_id -> how many times execute() ran it
        self.abort_calls = 0
        self.moves: list[dict[str, Any]] = []  # one entry per finished move (simulation numbers)
        self._state = DriverState.DISCONNECTED
        self._detail = ""
        self._abort = threading.Event()
        self._lock = threading.Lock()  # guards _state/_detail; never held while the physics runs
        self._physics = threading.Lock()  # only one command drives the physics at a time
        self._last_sync = 0.0
        self.world.listeners.append(self._on_world_event)

    def build(self) -> Bench:
        """Build the physics bench (about half a second). connect() does it if needed;
        call it early to open a viewer window on bench.m / bench.d before a run."""
        if self.bench is None:
            self.bench = Bench(start="park", speed=self.speed, should_stop=self._abort.is_set, setup=self.setup,
                               zone_holder=lambda: self.world.zone.holder, zone_owner=self.name,
                               on_step=self._on_step)
            self.bench.tint_wells(self.world.plate.volumes_ul)
            self._emit_motion(force=True, wells=True)
        return self.bench

    # --- the contract -------------------------------------------------------------

    def connect(self) -> None:
        if self.faults.take(self.name, FaultKind.CONNECT_FAIL):
            self._set(DriverState.DISCONNECTED, "simulated connection failure")
            raise ConnectionError(f"{self.name}: simulated connection failure")
        b = self.build()
        self._abort.clear()
        physics = b.plate_location()
        if self.world.plate_location != physics:
            self._set(DriverState.ERROR, "plate location disagreement")
            raise RuntimeError(f"the orchestrator says the plate is at {self.world.plate_location}, "
                               f"but the MuJoCo bench has it at {physics}")
        if b.arm_in_zone() and not self.world.zone.acquire(self.name):
            raise ConnectionError(f"{self.name} is inside the OT-2 zone, which {self.world.zone.holder} holds")
        self._set(DriverState.IDLE, "connected (MuJoCo physics)")

    def status(self) -> DriverStatus:
        with self._lock:
            state, detail = self._state, self._detail
        if state == DriverState.IDLE and self.faults.take(self.name, FaultKind.STATUS_GLITCH):
            state, detail = DriverState.BUSY, "still homing (simulated status glitch)"
        return DriverStatus(name=self.name, state=state, detail=detail, holding_plate=self.holding_plate)

    @property
    def holding_plate(self) -> bool:
        b = self.bench
        return bool(b is not None and b.holding)

    def validate(self, cmd: Command) -> Result:
        """Preflight dry run: every place named must be one the arm has taught poses for."""
        if cmd.action != "move_plate":
            return Result(ok=True)
        known = set(nests(self.setup))
        src, dst = cmd.params.get("source"), cmd.params.get("destination")
        for label, place in (("source", src), ("destination", dst)):
            if place not in known:
                return Result(ok=False, message=f"move_plate {label} '{place}' is not a place the arm knows "
                                                f"({', '.join(sorted(known))})", error_code="BAD_PARAMS")
        if src == dst:
            return Result(ok=False, message=f"move_plate from {src} to itself", error_code="BAD_PARAMS")
        return Result(ok=True)

    def execute(self, cmd: Command, timeout_s: float) -> Result:
        self.executions[cmd.step_id] += 1
        if self._state == DriverState.DISCONNECTED:
            raise ConnectionError(f"{self.name} is not connected")
        if cmd.action not in self.supported_actions:
            return Result(ok=False, message=f"{self.name} does not know action '{cmd.action}'",
                          error_code="UNKNOWN_ACTION")

        fault = self.faults.take_step(cmd.step_id)
        if fault == FaultKind.TRANSIENT:
            return Result(ok=False, message=f"{cmd.action}: servo glitch before moving, try again (simulated)",
                          error_code="TRANSIENT", retryable=True)
        if fault == FaultKind.ERROR:
            self._set(DriverState.ERROR, "simulated servo fault")
            return Result(ok=False, message=f"{cmd.action}: servo fault reported before moving (simulated)",
                          error_code="FAULT")
        if not self._physics.acquire(timeout=1.0):
            return Result(ok=False, message=f"{self.name} is still finishing another command", error_code="BUSY")
        try:
            self._set(DriverState.BUSY, f"{cmd.action} ({cmd.step_id})")
            if cmd.action == "home":
                result = self._home(fault)
            else:
                result = self._move_plate(cmd, fault)
        except BenchError as exc:
            self._set(DriverState.ERROR, str(exc))
            result = Result(ok=False, message=str(exc), error_code=exc.code)
        except (BenchAborted, _Stopped):
            result = Result(ok=False, message="aborted mid-move; the arm stopped where it was", error_code="ABORTED")
        finally:
            self._sync_world()
            self._release_zone_if_clear()
            self._physics.release()
            self._sync_viewer(force=True)
            self._emit_motion(force=True)
        if result.ok:
            self._set(DriverState.IDLE, "ready")
        elif self._state == DriverState.BUSY:
            self._set(DriverState.ERROR, result.message)
        return result

    def abort(self) -> None:
        if self.faults.take(self.name, FaultKind.ABORT_HANG):
            _NEVER.wait()  # abort itself is stuck (simulated); the orchestrator must not wait forever
        self.abort_calls += 1
        self._abort.set()  # the physics loop sees this on its very next step and freezes the arm
        if self._state == DriverState.DISCONNECTED:
            raise ConnectionError(f"{self.name}: cannot send abort, machine is disconnected")
        self._set(DriverState.ABORTED, "abort requested")

    # --- the actions -----------------------------------------------------------------

    def _home(self, fault: FaultKind | None) -> Result:
        b = self.bench
        if fault == FaultKind.HANG:
            self._hang()
        if fault == FaultKind.DISCONNECT:
            self._disconnect("home")
        here = float(b.d.qpos[b.rail_adr]) if b.has_rail else 0.0
        home_rail = b.rail_of("hotel")
        park = [(b.d.qpos[b.qadr].copy(), here), *b._travel_path(here, home_rail), (b.pose("hotel", "tuck"), home_rail)]
        if b.path_enters_zone(park) and not self.world.zone.acquire(self.name):
            return self._zone_refused()
        b.park()
        return Result(ok=True, message="parked (simulated)")

    def _move_plate(self, cmd: Command, fault: FaultKind | None) -> Result:
        b = self.bench
        src, dst = cmd.params.get("source"), cmd.params.get("destination")
        physics = b.plate_location()
        with self.world.lock:
            record, tray_open = self.world.plate_location, self.world.reader_tray_open
        if record != physics:
            return Result(ok=False, message=f"the orchestrator says the plate is at {record} but the "
                                            f"physics has it at {physics}", error_code="LOCATION_MISMATCH")
        if physics != src:
            return Result(ok=False, message=f"no plate at {src} (plate is at {physics})",
                          error_code="PLATE_NOT_AT_SOURCE")
        if dst not in b.nests or dst == src:
            return Result(ok=False, message=f"can't move the plate to '{dst}'", error_code="BAD_PARAMS")
        if W.READER_TRAY in (src, dst) and not tray_open:
            return Result(ok=False, message="reader tray is closed", error_code="TRAY_CLOSED")
        for place in (src, dst):
            blocked = self.world.place_blocked(place)
            if blocked:
                return Result(ok=False, message=f"won't reach into {place}: {blocked}", error_code="PLACE_BLOCKED")
        uses_zone = b.path_enters_zone(b.move_path(src, dst))
        if uses_zone and not self.world.zone.acquire(self.name):
            return self._zone_refused()

        t0 = b.d.time
        hits_before = (dict(b.report.arm_hits), dict(b.report.plate_hits))
        b.pick(src)  # the grasp check runs inside: when the jaws close, and while the plate is held
        self._sync_world()  # the plate is now in the gripper
        if fault in (FaultKind.HANG, FaultKind.DROP_PLATE, FaultKind.DISCONNECT):
            b.carry_partway(src, dst, 0.5)
            if fault == FaultKind.HANG:
                self._hang()
            if fault == FaultKind.DISCONNECT:
                self._disconnect("move_plate")
            where = b.drop()
            self._set(DriverState.ERROR, "plate dropped")
            return Result(ok=False, message=f"plate dropped between {src} and {dst} (simulated); "
                                            f"it came to rest at: {where}",
                          error_code="PLATE_DROPPED", data={"plate_at": where})
        placement = b.place(dst)
        if dst in (W.OT2_SLOT_1, CENTRIFUGE):
            b.park()  # step back out of the OT-2 so it can run its protocol (the centrifuge: so its lid can close)
        move = {
            "plate_from": src,
            "plate_at": b.plate_location(),
            "placement": placement.as_dict(),
            "used_ot2_zone": uses_zone,
            "sim_seconds": round(b.d.time - t0, 2),
            "new_arm_contacts": _new_hits(b.report.arm_hits, hits_before[0]),
            "new_carried_plate_contacts": _new_hits(b.report.plate_hits, hits_before[1]),
            "numbers": "simulation (MuJoCo physics)",
        }
        self.moves.append(move)
        return Result(ok=True, message="move_plate done (simulated)", data=move)

    # --- fault helpers ------------------------------------------------------------------

    def _hang(self) -> None:
        """Frozen: no more motion until abort() (a carried plate stays in hand)."""
        self.bench.freeze()
        self._abort.wait()
        raise _Stopped()

    def _disconnect(self, action: str) -> None:
        self.bench.freeze()
        self._set(DriverState.DISCONNECTED, f"connection lost during {action}")
        raise ConnectionError(f"{self.name}: connection lost during {action} (simulated)")

    def _zone_refused(self) -> Result:
        return Result(ok=False, message=f"the OT-2 zone is in use by {self.world.zone.holder}; "
                                        "the arm will not reach in", error_code="ZONE_LOCKED")

    # --- keeping things in step -------------------------------------------------------------

    def _sync_world(self) -> None:
        """The physics is the truth about where the plate is; copy it to the orchestrator's record."""
        if self.bench is not None:
            where = self.bench.plate_location()
            with self.world.lock:
                self.world.plate_location = where

    def _release_zone_if_clear(self) -> None:
        if self.bench is not None and not self.bench.arm_in_zone():
            self.world.zone.release(self.name)

    def _on_world_event(self, event: str) -> None:
        """After the OT-2 fills the plate, tint each MuJoCo well by its volume."""
        if event == "volumes" and self.bench is not None:
            with self.world.lock:
                volumes = dict(self.world.plate.volumes_ul)
            self.bench.tint_wells(volumes)
            self._sync_viewer(force=True)
            self._emit_motion(force=True, wells=True)

    def watch(self, sink: Callable[[dict[str, Any]], None] | None) -> None:
        """Send the 3D view's frames to `sink` from now on (None: stop). If the bench is
        already built, the current pose and well colours go out straight away."""
        self.motion = sink
        if self.bench is not None:
            self._emit_motion(force=True, wells=True)

    def _on_step(self) -> None:
        """After every physics step: refresh an open viewer window, send a 3D-view frame when due."""
        self._sync_viewer()
        self._emit_motion()

    def _emit_motion(self, force: bool = False, wells: bool = False) -> None:
        sink, b = self.motion, self.bench
        if sink is None or b is None:
            return
        try:
            if self._tap is None:
                from ..sim.view3d import MotionTap

                self._tap = MotionTap(b.m)
            if wells:
                sink({"kind": "wells", **self._tap.wells(b.m)})
            if force or self._tap.due(b.d.time):
                frame = {"kind": "frame", **self._tap.frame(b.d)}
                if force:
                    frame["key"] = True  # a pose worth keeping (e.g. the end of a move): never skipped
                sink(frame)
        except Exception:
            self.motion = None  # a broken display must never break the arm's move

    def _sync_viewer(self, force: bool = False) -> None:
        v = self.viewer
        if v is None:
            return
        now = time.perf_counter()
        if force or now - self._last_sync >= 1 / VIEWER_FPS:
            self._last_sync = now
            try:
                v.sync()
            except Exception:
                self.viewer = None  # the window was closed: carry on without it

    def _set(self, state: DriverState, detail: str) -> None:
        with self._lock:
            self._state = state
            self._detail = detail


def _new_hits(after: dict[str, float], before: dict[str, float]) -> dict[str, float]:
    return {k: round(v, 3) for k, v in after.items() if v > before.get(k, 0.0)}
