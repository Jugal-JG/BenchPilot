"""MujocoPlateReader: the plate reader's tray in the MuJoCo physics bench.

The same machine, actions and numbers as the mock reader (drivers/fake.py:
FakePlateReader: open_tray, close_tray, read), but its tray is the sliding tray of the
arm's physics bench (sim/scene.py), so the 3D view and the replay show what a reader does:

  * open_tray / close_tray slide the tray out or in with its motor. It will not close on
    the arm.
  * read pulls the tray in with the plate on it, checks in the physics that the plate rode
    in, measures, and pushes the tray back out for the arm.
  * a fault on a read (hang, error, glitch, lost connection) happens before the tray moves,
    as with the mock, so the plate stays on the open tray. An abort while the tray moves
    stops it where it is, and the reader reports it closed if it is more than half way in
    (the arm then won't reach in).

What stays a mock: the measurement. The absorbance numbers come from the simulated
volumes in the wells plus noise (measure_plate), as before; no light is simulated.

It shares the arm driver's bench and physics lock (one physics world, one command at a
time), so it needs the MuJoCo arm. ALL NUMBERS ARE SIMULATION NUMBERS.
"""

from __future__ import annotations

from contextlib import contextmanager
from typing import Iterator

from ..faults import FaultInjector, FaultKind
from ..sim.bench import Bench, BenchAborted, BenchError
from . import world as W
from .base import Command, Result
from .fake import FakePlateReader, measure_plate
from .mujoco_arm import MujocoArm

LOCK_WAIT_S = 2.0  # wait at most this long for the arm to finish with the physics
READ_S = 1.0  # simulated seconds the plate spends in the reader while it measures


class MujocoPlateReader(FakePlateReader):
    ACTION_DURATIONS = {"open_tray": 0.0, "close_tray": 0.0, "read": 0.0}  # the physics sets the times

    def __init__(self, name: str = "reader", *, arm: MujocoArm, faults: FaultInjector | None = None,
                 world: W.FakeWorld | None = None) -> None:
        super().__init__(name, time_scale=1.0, faults=faults, world=world or arm.world)
        self.arm = arm

    def connect(self) -> None:
        super().connect()
        b = self.arm.build()
        with self._physics() as b:
            if b is None:
                raise ConnectionError(f"{self.name}: the physics is busy")
            # the tray starts where this reader says it is (closed unless something opened it)
            if b.tray_closed() == self.world.reader_tray_open:
                b.put_tray(closed=not self.world.reader_tray_open)
        self._set(self._state, "connected (MuJoCo physics)")

    # --- actions ----------------------------------------------------------------------------

    def _perform(self, cmd: Command, duration: float, fault: FaultKind | None) -> Result:
        if cmd.action == "read" and self.world.plate_location != W.READER_TRAY:
            return Result(ok=False, message="no plate on the tray", error_code="NO_PLATE")
        with self._physics() as b:
            if b is None:
                return self._busy()
            try:
                if cmd.action == "read":
                    return self._read(b, cmd)
                closing = cmd.action == "close_tray"
                if closing and b.arm_near_reader_tray():
                    return self._arm_in_the_way()
                b.set_tray(closed=closing)
                self.world.reader_tray_open = not closing
                return Result(ok=True, message=f"tray {'in' if closing else 'out'} (simulated)",
                              data={"simulated": True})
            except BenchAborted:
                return self._aborted()
            except BenchError as exc:
                return Result(ok=False, message=str(exc), error_code=exc.code)
            finally:
                self.world.reader_tray_open = not b.tray_closed()

    def _read(self, b: Bench, cmd: Command) -> Result:
        if b.plate_location() != W.READER_TRAY:
            return Result(ok=False, message=f"no plate on the tray (the physics has it at {b.plate_location()})",
                          error_code="NO_PLATE")
        if b.arm_near_reader_tray():
            return self._arm_in_the_way()
        t0 = b.d.time
        b.set_tray(closed=True)
        if b.plate_location() != W.READER_TRAY:
            b.set_tray(closed=False)
            return Result(ok=False, message=f"the plate did not ride into the reader on its tray; it is at "
                                            f"{b.plate_location()} (simulated)", error_code="PLATE_NOT_IN_READER")
        b.wait(READ_S)  # measuring (the numbers themselves come from the simulated volumes)
        seed = f"{cmd.step_id}:{cmd.params.get('noise_seed', 0)}:{self.executions[cmd.step_id]}"
        data = measure_plate(self.world.plate, cmd.params, seed)
        b.set_tray(closed=False)
        data["tray_sim_seconds"] = round(b.d.time - t0, 2)
        return Result(ok=True, message="read done: tray in, measured, tray out (simulated)", data=data)

    # --- helpers ----------------------------------------------------------------------------

    @contextmanager
    def _physics(self) -> Iterator[Bench | None]:
        """Drive the arm's physics bench, alone; stop if this reader or the arm is aborted."""
        arm = self.arm
        if not arm._physics.acquire(timeout=LOCK_WAIT_S):
            yield None
            return
        b = arm.bench
        stop = b.should_stop
        b.should_stop = lambda: self._abort.is_set() or bool(stop and stop())
        try:
            yield b
        finally:
            b.should_stop = stop
            arm._physics.release()
            arm._emit_motion(force=True)

    def _busy(self) -> Result:
        return Result(ok=False, message=f"{self.name}: the physics is busy with another command; try again",
                      error_code="BUSY", retryable=True)

    def _arm_in_the_way(self) -> Result:
        return Result(ok=False, message="won't move the tray: the arm is over it", error_code="ARM_IN_THE_WAY",
                      retryable=True)
