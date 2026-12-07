"""Fake drivers: stand-ins for the three machines.

They do no physics and no liquid handling. Each action waits a short,
fixed time, updates the shared FakeWorld (where the plate is) and returns
OK. A FaultInjector can make them misbehave on purpose: hang, error, drop
the plate, disconnect, and so on. That is how we test safe stops.
"""

from __future__ import annotations

import random
import threading
from collections import Counter
from typing import Any

from ..faults import FaultInjector, FaultKind
from . import world as W
from .base import Command, Driver, DriverState, DriverStatus, Result

_NEVER = threading.Event()  # never set: waiting on it blocks forever (used by abort_hang)


class FakeDriver(Driver):
    #: How long each action pretends to take, in seconds (before time_scale).
    ACTION_DURATIONS: dict[str, float] = {}
    RETRY_SAFE_ACTIONS: frozenset[str] = frozenset()
    #: If True, a "hang" fault is handled inside _perform (e.g. the arm
    #: freezes mid-carry with the plate in its gripper) instead of up front.
    HANGS_INSIDE_ACTION = False

    def __init__(
        self,
        name: str,
        *,
        time_scale: float = 1.0,
        faults: FaultInjector | None = None,
        world: W.FakeWorld | None = None,
    ) -> None:
        self.name = name
        self.supported_actions = frozenset(self.ACTION_DURATIONS)
        self.retry_safe_actions = self.RETRY_SAFE_ACTIONS
        self.time_scale = time_scale
        self.faults = faults or FaultInjector()
        self.world = world or W.FakeWorld()
        self.executions: Counter[str] = Counter()  # step_id -> how many times execute() ran it
        self.abort_calls = 0
        self._state = DriverState.DISCONNECTED
        self._detail = ""
        self._holding = False
        self._abort = threading.Event()
        self._lock = threading.Lock()

    # --- contract ---------------------------------------------------------

    def connect(self) -> None:
        if self.faults.take(self.name, FaultKind.CONNECT_FAIL):
            self._set(DriverState.DISCONNECTED, "simulated connection failure")
            raise ConnectionError(f"{self.name}: simulated connection failure")
        self._abort.clear()
        self._set(DriverState.IDLE, "connected (fake)")

    def status(self) -> DriverStatus:
        with self._lock:
            state, detail, holding = self._state, self._detail, self._holding
        if state == DriverState.IDLE and self.faults.take(self.name, FaultKind.STATUS_GLITCH):
            state, detail = DriverState.BUSY, "still homing (simulated status glitch)"
        return DriverStatus(name=self.name, state=state, detail=detail, holding_plate=holding)

    def execute(self, cmd: Command, timeout_s: float) -> Result:
        self.executions[cmd.step_id] += 1
        if self._state == DriverState.DISCONNECTED:
            raise ConnectionError(f"{self.name} is not connected")
        if cmd.action not in self.supported_actions:
            return Result(ok=False, message=f"{self.name} does not know action '{cmd.action}'", error_code="UNKNOWN_ACTION")

        fault = self.faults.take_step(cmd.step_id)
        self._set(DriverState.BUSY, f"{cmd.action} ({cmd.step_id})")
        duration = self.ACTION_DURATIONS[cmd.action] * self.time_scale

        if fault == FaultKind.HANG and not self.HANGS_INSIDE_ACTION:
            self._abort.wait()  # stuck: only abort() releases it
            return Result(ok=False, message="aborted while hung", error_code="ABORTED")
        if fault == FaultKind.DISCONNECT:
            self._wait(duration / 2)
            self._set(DriverState.DISCONNECTED, f"connection lost during {cmd.action}")
            raise ConnectionError(f"{self.name}: connection lost during {cmd.action} (simulated)")
        if fault == FaultKind.ERROR:
            if self._wait(duration):
                return self._aborted()
            self._set(DriverState.ERROR, f"simulated fault during {cmd.action}")
            return Result(ok=False, message=f"simulated fault during {cmd.action}", error_code="FAULT")
        if fault == FaultKind.TRANSIENT:
            if self._wait(duration / 2):
                return self._aborted()
            self._set(DriverState.IDLE, "ready")
            return Result(
                ok=False, message=f"{cmd.action} glitch, try again (simulated)", error_code="TRANSIENT", retryable=True
            )

        result = self._perform(cmd, duration, fault)
        if result.ok:
            self._set(DriverState.IDLE, "ready")
        elif self._state == DriverState.BUSY:
            self._set(DriverState.ERROR, result.message)
        return result

    def abort(self) -> None:
        if self.faults.take(self.name, FaultKind.ABORT_HANG):
            _NEVER.wait()  # abort itself is stuck (simulated); the orchestrator must not wait forever
        self.abort_calls += 1
        self._abort.set()
        if self._state == DriverState.DISCONNECTED:
            raise ConnectionError(f"{self.name}: cannot send abort, machine is disconnected")
        self._set(DriverState.ABORTED, "abort requested")

    # --- helpers ----------------------------------------------------------

    def _perform(self, cmd: Command, duration: float, fault: FaultKind | None) -> Result:
        """Do the action for real (well, pretend). Subclasses override."""
        if self._wait(duration):
            return self._aborted()
        return Result(ok=True, message=f"{cmd.action} done")

    def _wait(self, seconds: float) -> bool:
        """Sleep, but wake early if aborted. Returns True if aborted."""
        return self._abort.wait(seconds)

    def _aborted(self) -> Result:
        return Result(ok=False, message="aborted mid-action", error_code="ABORTED")

    def _set(self, state: DriverState, detail: str) -> None:
        with self._lock:
            self._state = state
            self._detail = detail


class FakeArm(FakeDriver):
    """Pretend SO-101 arm. Later replaced by a MuJoCo-simulated arm."""

    ACTION_DURATIONS = {"home": 0.3, "move_plate": 1.0}
    RETRY_SAFE_ACTIONS = frozenset()  # an arm move is never blindly repeated
    HANGS_INSIDE_ACTION = True  # freezes mid-carry, plate in hand: the worst case

    def _perform(self, cmd: Command, duration: float, fault: FaultKind | None) -> Result:
        if cmd.action != "move_plate":
            if fault == FaultKind.HANG:
                self._abort.wait()
                return self._aborted()
            return super()._perform(cmd, duration, fault)
        src, dst = cmd.params.get("source"), cmd.params.get("destination")
        with self.world.lock:
            if self.world.plate_location != src:
                return Result(ok=False, message=f"no plate at {src} (plate is at {self.world.plate_location})",
                              error_code="PLATE_NOT_AT_SOURCE")
            if W.READER_TRAY in (src, dst) and not self.world.reader_tray_open:
                return Result(ok=False, message="reader tray is closed", error_code="TRAY_CLOSED")
            for place in (src, dst):
                blocked = self.world.place_blocked(place)
                if blocked:
                    return Result(ok=False, message=f"won't reach into {place}: {blocked}", error_code="PLACE_BLOCKED")
            # Zone lock: never reach into the OT-2 while it is running a protocol.
            needs_zone = W.OT2_SLOT_1 in (src, dst)
            if needs_zone and not self.world.zone.acquire(self.name):
                return Result(ok=False, message=f"the OT-2 zone is in use by {self.world.zone.holder}; "
                                                "the arm will not reach in", error_code="ZONE_LOCKED")
            self.world.plate_location = W.GRIPPER
        self._holding = True

        if self._wait(duration / 2):
            return self._aborted()  # stopped mid-air: plate stays in the gripper
        if fault == FaultKind.HANG:
            self._abort.wait()  # frozen mid-carry; only abort() releases it
            return self._aborted()  # plate stays in the gripper
        if fault == FaultKind.DROP_PLATE:
            with self.world.lock:
                self.world.plate_location = W.FLOOR
            self._holding = False
            self.world.zone.release(self.name)  # the fake arm has no shape: it is out of the zone at once
            self._set(DriverState.ERROR, "plate dropped")
            return Result(ok=False, message=f"plate dropped between {src} and {dst} (simulated)", error_code="PLATE_DROPPED")
        if self._wait(duration / 2):
            return self._aborted()

        with self.world.lock:
            self.world.plate_location = dst
        self._holding = False
        # An aborted or frozen move above keeps the zone: the arm may still be inside the OT-2.
        self.world.zone.release(self.name)
        return Result(ok=True, message="move_plate done", data={"plate_from": src, "plate_at": dst})


class FakeOT2(FakeDriver):
    """Pretend OT-2. Does not read the protocol file: it just puts `fake_volume_ul`
    (default 100) into every well. The real simulator-backed driver is SimOT2."""

    ACTION_DURATIONS = {"home": 0.3, "run_protocol": 2.0}

    def execute(self, cmd: Command, timeout_s: float) -> Result:
        """A protocol run holds the OT-2 zone from start to finish (even if it hangs),
        so the arm cannot reach in while the OT-2 is working."""
        if cmd.action != "run_protocol" or self._state == DriverState.DISCONNECTED:
            return super().execute(cmd, timeout_s)
        if not self.world.zone.acquire(self.name):
            self.executions[cmd.step_id] += 1
            return Result(ok=False, message=f"the OT-2 zone is in use by {self.world.zone.holder}",
                          error_code="ZONE_LOCKED")
        try:
            return super().execute(cmd, timeout_s)
        finally:
            self.world.zone.release(self.name)

    def _perform(self, cmd: Command, duration: float, fault: FaultKind | None) -> Result:
        if cmd.action == "run_protocol" and self.world.plate_location != W.OT2_SLOT_1:
            return Result(ok=False, message="no plate in slot 1", error_code="NO_PLATE")
        result = super()._perform(cmd, duration, fault)
        if result.ok and cmd.action == "run_protocol":
            vol = float(cmd.params.get("fake_volume_ul", 100))
            with self.world.lock:
                for well in W.WELLS_96:
                    self.world.plate.volumes_ul[well] = self.world.plate.volumes_ul.get(well, 0.0) + vol
            self.world.notify("volumes")
            result.data = {"protocol": cmd.params.get("protocol"), "simulator": "fake", "wells_filled": 96}
        return result


#: The simulated reader's noise and the default tracer dye strength (also used by the
#: plan assistant to tell whether a volume check is meaningful for a small volume).
READER_NOISE_SD_ABS = 0.002
DEFAULT_DYE_ABS_PER_CM = 1.0


def measure_plate(plate: W.PlateState, params: dict[str, Any], seed: str) -> dict[str, Any]:
    """The mock plate reader's physics, in four lines of arithmetic.

    1. Liquid height in a well = volume / well floor area   (100 uL in a Corning well ~ 2.7 mm)
    2. Absorbance = blank + dye_strength x height            (Beer-Lambert law: more liquid, more absorbed light)
    3. Add random noise, like a real instrument.
    4. Work backwards from the noisy absorbance to an estimated volume,
       and pass the plate only if every well is within tolerance of the expected volume.
    """
    wells = W.WELLS_96 if params.get("wells", "all") == "all" else list(params["wells"])
    blank = float(params.get("blank_abs", 0.045))  # plastic + plain water
    dye = float(params.get("dye_abs_per_cm", DEFAULT_DYE_ABS_PER_CM))  # absorbance of 1 cm of the dyed water
    noise_sd = float(params.get("noise_sd_abs", READER_NOISE_SD_ABS))
    expected = params.get("expected_volume_ul")
    tol_pct = float(params.get("tolerance_pct", 5))
    area = plate.well_area_mm2
    rng = random.Random(seed)  # fixed seed: the same run gives the same "noise"

    absorbance, estimated = {}, {}
    for w in wells:
        height_cm = plate.volumes_ul.get(w, 0.0) / area / 10  # uL = mm^3; mm^3 / mm^2 = mm; /10 = cm
        a = blank + dye * height_cm + rng.gauss(0, noise_sd)
        absorbance[w] = round(a, 4)
        estimated[w] = round(max(0.0, (a - blank) / dye) * 10 * area, 1)

    data: dict[str, Any] = {
        "wavelength_nm": params.get("wavelength_nm", 600),
        "absorbance": absorbance,
        "estimated_volume_ul": estimated,
    }
    if expected is not None:
        expected = float(expected)
        limit = expected * tol_pct / 100
        out = [w for w in wells if abs(estimated[w] - expected) > limit]
        vals = list(estimated.values())
        mean = sum(vals) / len(vals)
        sd = (sum((v - mean) ** 2 for v in vals) / max(1, len(vals) - 1)) ** 0.5
        data["qc"] = {
            "passed": not out,
            "expected_volume_ul": expected,
            "tolerance_pct": tol_pct,
            "wells_checked": len(wells),
            "wells_out_of_tolerance": out,
            "mean_ul": round(mean, 1),
            "min_ul": min(vals),
            "max_ul": max(vals),
            "cv_pct": round(100 * sd / mean, 2) if mean else None,
        }
    return data


class FakePlateReader(FakeDriver):
    """Mock absorbance plate reader. Its numbers come from the volumes actually in
    the wells (see measure_plate), plus noise; no real light is measured."""

    ACTION_DURATIONS = {"open_tray": 0.3, "close_tray": 0.3, "read": 1.0}
    RETRY_SAFE_ACTIONS = frozenset({"read"})  # reading twice changes nothing and moves no plate

    def _perform(self, cmd: Command, duration: float, fault: FaultKind | None) -> Result:
        if cmd.action == "read" and self.world.plate_location != W.READER_TRAY:
            return Result(ok=False, message="no plate on the tray", error_code="NO_PLATE")
        result = super()._perform(cmd, duration, fault)
        if not result.ok:
            return result
        if cmd.action in ("open_tray", "close_tray"):
            self.world.reader_tray_open = cmd.action == "open_tray"
        if cmd.action == "read":
            # The tray closes, the reading happens, the tray opens again.
            self.world.reader_tray_open = True
            seed = f"{cmd.step_id}:{cmd.params.get('noise_seed', 0)}:{self.executions[cmd.step_id]}"
            result.data = measure_plate(self.world.plate, cmd.params, seed)
        return result
