"""MujocoCentrifuge: the plate centrifuge in MuJoCo physics (the "centrifuge" bench setup).

The same machine, rules and actions as the mock (drivers/centrifuge.py: open_lid,
close_lid, spin with rpm, duration_s and counterbalance), but the lid and the rotor are
rigid bodies in the arm's physics bench (sim/scene.py, sim/bench.py):

  * open_lid / close_lid swing the hinged lid with its motor. The lid stays locked while
    the rotor turns or is not yet back at its loading angle, and will not close on the arm.
  * spin drives the rotor's motor (torque-limited) up to the plan's rpm at 200 rpm per
    second, holds it for duration_s, brakes, and indexes the rotor back to its loading
    angle so the arm can pick the plate up again. The speeds reported are measured in the
    physics. During the spin the plate rides locked in its carrier (MuJoCo's soft contacts
    at its 5 ms step can't hold a plate at ~80 g).
  * abort cuts the motor: the rotor coasts down on its bearing friction and drag (the
    physics keeps running in the background until it has stopped), and the lid stays
    locked until then.

What stays a mock: the liquid. MuJoCo has no fluids, so nothing in the wells moves; the
spin's effect on the water (pulled down, bubbles gone) is only what the plan says it is for.

It shares the arm driver's bench and physics lock (one physics world, one command at a
time), so it needs the MuJoCo arm built on the same setup. ALL NUMBERS ARE SIMULATION NUMBERS.
"""

from __future__ import annotations

import math
import threading

from ..faults import FaultInjector, FaultKind
from ..sim import layout as L
from ..sim.bench import BenchAborted, BenchError
from . import world as W
from .base import Command, Result
from .centrifuge import PLACE, MockCentrifuge, rcf_g
from .mujoco_arm import MujocoArm

LOCK_WAIT_S = 2.0  # wait at most this long for the arm to finish with the physics


class MujocoCentrifuge(MockCentrifuge):
    ACTION_DURATIONS = {"open_lid": 0.0, "close_lid": 0.0, "spin": 0.0}  # the physics sets the times

    def __init__(self, name: str = "centrifuge", *, arm: MujocoArm, faults: FaultInjector | None = None,
                 world: W.FakeWorld | None = None) -> None:
        super().__init__(name, time_scale=1.0, faults=faults, world=world or arm.world)
        if arm.setup != "centrifuge":
            raise ValueError("the MuJoCo centrifuge needs the MuJoCo arm built on the 'centrifuge' bench setup")
        self.arm = arm
        self.spins: list[dict] = []  # one entry per finished spin (simulation numbers)
        self._coasting = threading.Event()

    # --- the rotor, read from the physics ----------------------------------------------

    def rotor_turning(self) -> bool:
        b = self.arm.bench
        return b is not None and b.rotor_turning()

    def connect(self) -> None:
        super().connect()
        b = self.arm.build()
        self.lid_open = b.lid_angle() < L.LID_OPEN / 2
        self._set(self._state, "connected (MuJoCo physics)")

    # --- actions ----------------------------------------------------------------------------

    def _perform(self, cmd: Command, duration: float, fault: FaultKind | None) -> Result:
        if cmd.action == "spin":
            return self._spin(cmd, duration, fault)
        if fault == FaultKind.HANG:
            self._abort.wait()
            return self._aborted()
        opening = cmd.action == "open_lid"
        if opening and self.rotor_turning():
            return Result(ok=False, message="the lid stays locked until the rotor stops; try again",
                          error_code="LID_LOCKED", retryable=True)
        with self._physics() as b:
            if b is None:
                return self._busy()
            if not opening and b.arm_near_centrifuge():
                return Result(ok=False, message="won't close the lid: the arm is over the centrifuge",
                              error_code="ARM_IN_THE_WAY", retryable=True)
            try:
                b.set_lid(opening)
            except BenchAborted:
                return self._aborted()
            except BenchError as exc:
                return Result(ok=False, message=str(exc), error_code=exc.code)
        self.lid_open = opening
        return Result(ok=True, message=f"lid {'open' if opening else 'closed'} (simulated)",
                      data={"lid_angle_deg": round(math.degrees(b.lid_angle()), 1), "simulated": True})

    def _spin(self, cmd: Command, duration: float, fault: FaultKind | None) -> Result:
        checked = self.validate(cmd)
        if not checked.ok:
            return checked
        if self.lid_open:
            return Result(ok=False, message="won't spin with the lid open", error_code="LID_OPEN")
        if self.world.plate_location != PLACE:
            return Result(ok=False, message=f"no plate in the rotor (plate is at {self.world.plate_location})",
                          error_code="NO_PLATE")
        rpm, secs = float(cmd.params["rpm"]), float(cmd.params["duration_s"])
        lock = self.arm._physics
        if not lock.acquire(timeout=LOCK_WAIT_S):
            return self._busy()
        b = self.arm.bench
        handed_over = False
        try:
            if b.plate_location() != PLACE:
                return Result(ok=False, message=f"no plate in the rotor (the physics has it at {b.plate_location()})",
                              error_code="NO_PLATE")
            # a hang: the controller stops answering mid-spin, the motor keeps going until abort()
            try:
                rep = b.spin(rpm, math.inf if fault == FaultKind.HANG else secs, stop=self._abort.is_set)
            except BenchError as exc:  # e.g. the rotor would not come back to its loading angle
                return Result(ok=False, message=str(exc), error_code=exc.code)
            if rep.aborted:
                handed_over = True
                threading.Thread(target=self._coast, name="centrifuge-coast", daemon=True).start()
                return Result(ok=False, message="aborted mid-spin: the rotor is coasting to a stop, lid locked",
                              error_code="ABORTED", data={"spin": rep.as_dict(), "simulated": True})
        finally:
            if not handed_over:
                lock.release()
                self.arm._emit_motion(force=True)
        spin = {
            "rpm": rpm, "duration_s": secs, "rpm_reached": round(rep.rpm_reached, 1),
            "rpm_min_at_speed": round(rep.rpm_min_at_speed, 1),
            "rcf_g": round(rcf_g(rep.rpm_reached, L.ROTOR_R * 1000), 1), "rotor_radius_mm": L.ROTOR_R * 1000,
            "sim_seconds": round(rep.sim_seconds, 2), "index_error_deg": round(rep.index_error_deg, 3),
            "simulated": True, "physics": "MuJoCo rotor and lid; the liquid is not simulated",
        }
        self.spins.append(spin)
        return Result(ok=True, message=f"spun {secs:g} s at {rep.rpm_reached:.0f} rpm (simulated, MuJoCo)", data=spin)

    def _coast(self) -> None:
        """After an abort: keep the physics running until the rotor has run down and is indexed."""
        self._coasting.set()
        try:
            self.arm.bench.coast_to_stop()
        except Exception:
            pass  # a rotor that will not index stays "turning": the lid stays locked, which is safe
        finally:
            self._coasting.clear()
            self.arm._physics.release()
            self.arm._emit_motion(force=True)

    # --- helpers ----------------------------------------------------------------------------

    def _physics(self):
        arm = self.arm

        class _Hold:
            def __enter__(self_inner):
                self_inner.ok = arm._physics.acquire(timeout=LOCK_WAIT_S)
                return arm.bench if self_inner.ok else None

            def __exit__(self_inner, *exc):
                if self_inner.ok:
                    arm._physics.release()
                    arm._emit_motion(force=True)
                return False

        return _Hold()

    def _busy(self) -> Result:
        return Result(ok=False, message=f"{self.name}: the physics is busy with another command; try again",
                      error_code="BUSY", retryable=True)
